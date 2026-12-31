#!/usr/bin/env python3
"""WebSocket 9092 -> uArm Swift Pro: safe real-time base left/right control.

Hard firmware rules learned from source and hardware tests (do NOT violate):
- NEVER auto-poll P2206 during motion: uarm_gcode_P2206 -> get_current_angle() has
  a do{5 ADC samples}while(max-min>20) loop that blocks the MCU main loop when moving,
  starving get_available_commands() and overflowing serial RX (lost/garbled G-code).
- NEVER send M205 B: changing planner.min_segment_time from its factory 20000 causes
  planner hangs/deadlocks. Keep firmware defaults (M205/M204 untouched).
- P2220 reads current_position in RAM (no ADC), ~15ms reply: safe for telemetry.
- G2202 N0 V<deg> F<feed> rotates ONLY base joint N0 (single planner block, N1/N2 kept
  at current angles, no Cartesian IK rounding wiggle, no segment splitting).
  Firmware emits its reply AFTER planner.buffer_line() has accepted the block.
  Therefore stop-and-wait (send one G2202, wait its 'ok', then next) is exact
  hardware backpressure: planner full -> 'ok' delayed -> pump naturally slows down.

Web protocol (per-connection enable state):
  ARM_ON / ARM_OFF            enable/disable motion for this connection
  R_TO <deg>                  absolute target base angle (5..170 deg)
  R_SPEED <deg_s>             max base angular speed (10..60 deg/s, default 24)
  R_PUMP <period_ms> <max_step> <min_step>   tuning for pump (within safe bounds)
  PUMP_ON / PUMP_OFF          air pump (M2231)
  REFRESH                     full telemetry (safe commands only)
  ALLOW single queries: P2220, P2231, P2233, P2234, M2203 N0..N3
  PING                        heartbeat (silence >1.5s auto-disables this conn)
"""
import asyncio, json, math, os, re, threading, time
import numpy as np
from collections import deque
import serial
from websockets.asyncio.server import serve
from websockets.exceptions import ConnectionClosed

PORT = int(os.environ.get("UARM_BRIDGE_PORT", "9092"))
DEV = os.environ.get("UARM_DEV", "/dev/uarm")
FALLBACK_DEV = os.environ.get("UARM_FALLBACK_DEV", "/dev/ttyACM0")
BAUD = 115200
_HERE_DIR = os.path.dirname(os.path.abspath(__file__))
CONFIG_DIR = os.environ.get("SPARK_PICK_CONFIG_DIR") or os.path.join(os.path.dirname(_HERE_DIR), "config")
BANNER_WAIT = 2.0
MOVE_FEED = 4800
MAX_STEP_MM = 5.0
R_MIN, R_MAX = 5.0, 165.0
DEFAULT_DEG_S = 26.0
TELEMETRY_INTERVAL, CLOSE_GRACE = 0.30, 1800.0
HEARTBEAT_TIMEOUT = 1.5
SPEED_MIN, SPEED_MAX = 12.0, 40.0

ALLOW = {"P2220", "P2231", "P2233", "P2234",
         "M2203 N0", "M2203 N1", "M2203 N2", "M2203 N3",
         "P2400", "P2221",
         "M2211 N0 A900 T1", "M2211 N0 A910 T4", "M2211 N0 A920 T4",
         # Pure getE2PROMData flash reads (NO ADC, NO write, NO motion) for read-only motion parameter audit:
         "M2211 N0 A106 T4", "M2211 N0 A110 T4", "M2211 N0 A114 T4",
         "M2211 N0 A122 T4", "M2211 N0 A126 T4", "M2211 N0 A130 T4",
         "M2211 N0 A138 T2", "M2211 N0 A142 T2", "M2211 N0 A146 T2",
         "M2211 N0 A174 T2", "M2211 N0 A178 T4", "M2211 N0 A182 T4",
         "M2211 N0 A1030 T4", "M2211 N0 A1070 T4", "M2211 N0 A1090 T4", "M2211 N0 A1100 T4"}
REFRESH_CMDS = ["P2220", "M2203 N0", "P2231", "P2233", "P2234"]
XYZ_RE = re.compile(r"X(-?[\d.]+)\s+Y(-?[\d.]+)\s+Z(-?[\d.]+)", re.I)
V_RE = re.compile(r"V(-?[\d.]+)")
MOVE_RE = re.compile(r"^G2204\s+([XYZ])\s*([+-]?\d+(?:\.\d+)?)\s+F1000$")
POLAR_RE = re.compile(r"^G2205\s+([SR])\s*([+-]?\d+(?:\.\d+)?)\s+F(\d+)$")
RTO_RE = re.compile(r"^R_TO\s+([+-]?\d+(?:\.\d+)?)$")
RSPEED_RE = re.compile(r"^R_SPEED\s+(\d+(?:\.\d+)?)$")
RPUMP_RE = re.compile(r"^R_PUMP\s+(\d+(?:\.\d+)?)\s+(\d+(?:\.\d+)?)\s+(\d+(?:\.\d+)?)$")


def parse_xyz(text):
    m = XYZ_RE.search(text)
    return {"X": float(m.group(1)), "Y": float(m.group(2)), "Z": float(m.group(3))} if m else None


def polar_from_xyz(p):
    r = math.degrees(math.atan2(p["X"], -p["Y"]))
    if r < 0:
        r += 360.0
    return {"S": math.hypot(p["X"], p["Y"]), "R": r, "H": p["Z"]}


class ArmSerial:
    def __init__(self):
        self.lock = threading.RLock()
        self.cond = threading.Condition()
        self.target_lock = threading.Lock()
        self.s = None
        self.rx_thread = None
        self.rx_stop = threading.Event()
        self.rx_lines = deque(maxlen=200)
        self.in_flight = 0

        self.enabled_conns = set()
        self.conn_seen = {}
        self.last_error = None
        self.planned_R = None
        self.target_R = None
        self.S = 160.0
        self.pump_count = 0
        self.pump_last_ts = 0.0
        self.base_deg_s = DEFAULT_DEG_S

        self.sw_period = 0.035
        self.sw_max_step = 1.6
        self.sw_min_step = 0.25
        self.step_acc = 0.0
        self.last_sw_ts = 0.0
        self.pump_mode = "match"  # "match" (supply<=capacity stream) / "m400" / "sw"
        self.match_hz = 25.0
        self.match_kp = 10.0
        self.match_min_emit = 0.3
        self.match_max_step = 0.95
        self.match_acc = 0.0
        self.match_last_ts = 0.0
        self.match_tok = 2.0
        self.match_tok_ts = 0.0
        self.last_real_R = None
        self.last_real_ts = 0.0
        self.settle_sent_for = None
        self.settle_sent_ts = 0.0
        self.settle_feed = 1200
        # Stream + tail-seal pump parameters (visually tuned)
        self.p_inflight_max = 4
        self.p_hz = 50.0
        self.p_max_step = 1.4
        self.p_lead_s = 0.11
        self.p_idle_s = 0.14
        self.p_last_target_ts = 0.0
        self.p_settled = True
        self.p_vel = 0.0
        self.p_prev_target = None
        self.p_prev_target_ts = 0.0
        self.last_p_send_ts = 0.0
        self.last_rx_ts = time.time()
        self.pump_engine = "stream"   # "stream" (in_flight backpressure, low-latency) or "servo"
        self.sv_period = 0.08
        self.sv_kp = 4.0
        self.sv_horizon = 0.11
        self.sv_max_step = 3.0
        self.sv_deadband = 0.3
        # Two-click pick/place task state
        self.task_lock = threading.RLock()
        self.task_active = False
        self.base_hold = False
        self.task_holding = False
        self.task_abort = False
        self.task_thread = None
        self.calib_cache = None
        self.task_info = {"state": "idle", "step": "idle", "msg": "就绪", "pick_px": None,
                          "place_px": None, "z_contact": None, "p231": None, "lift_verified": False, "ts": 0.0}
        self.PICK_MAX_RETRIES = 1
        self.m400_step = 2.0
        self.m400_feed = 3600
        self.m400_gain = 0.8
        self.ack_seq = 0
        self._batch_err_lines = None
        self.tel_cache = {}

    # ---------------- Serial RX (only reader thread) ----------------
    def _rx_loop(self):
        buf = b""
        while not self.rx_stop.is_set():
            s = self.s
            if s is None:
                break
            try:
                data = s.read(128)
            except Exception:
                time.sleep(0.05)
                continue
            if not data:
                continue
            buf += data
            while b"\n" in buf:
                raw_line, buf = buf.split(b"\n", 1)
                line = raw_line.decode("utf-8", "replace").strip()
                if line:
                    self._on_line(line)

    def _on_line(self, line):
        self.last_rx_ts = time.time()
        low = line.lower()
        is_ok = low.startswith("ok")
        is_err = bool(re.match(r"^E\d+", line, re.I)) or ("unreachable" in low)
        with self.cond:
            if is_ok or is_err:
                self.in_flight = max(0, self.in_flight - 1)
                self.ack_seq += 1
                if self._batch_err_lines is not None and is_err:
                    self._batch_err_lines.append(line)
            self.rx_lines.append(line)
            if "unreachable" in low or is_err:
                self.last_error = "unreachable" if "unreachable" in low else line[:20]
            elif is_ok:
                self.last_error = None
            self.cond.notify_all()

    # ---------------- Lifecycle ----------------
    def open(self):
        with self.lock:
            with self.target_lock:
                self.enabled_conns.clear()
                self.conn_seen.clear()
                self.target_R = None
            if self.s is not None and self.s.is_open:
                return "already_open"
            import os
            dev = DEV if os.path.exists(DEV) else FALLBACK_DEV
            self.rx_stop.clear()
            self.s = serial.Serial(dev, BAUD, timeout=0.02, write_timeout=0.2)
            time.sleep(BANNER_WAIT)
            banner = self.s.read(8192)
            with self.cond:
                self.rx_lines.clear()
                self.in_flight = 0
            self.rx_thread = threading.Thread(target=self._rx_loop, name="arm-rx", daemon=True)
            self.rx_thread.start()
            self._query("G90", 0.2)   # absolute mode baseline
            self.planned_R = None
            for _ in range(3):
                xyz = parse_xyz(self._query("P2220", 0.4)["raw"])
                if xyz:
                    pol = polar_from_xyz(xyz)
                    self.planned_R, self.S = pol["R"], pol["S"]
                    break
            self.step_acc = 0.0
            return "opened %s banner=%dB" % (dev, len(banner))

    def close(self):
        with self.lock:
            with self.target_lock:
                self.enabled_conns.clear()
                self.conn_seen.clear()
                self.target_R = None
            self.rx_stop.set()
            if self.s is not None:
                try:
                    self.s.write(b"M2231 V0\n")
                    time.sleep(0.15)
                except Exception:
                    pass
                try:
                    self.s.close()
                except Exception:
                    pass
                self.s = None
            with self.cond:
                self.in_flight = 0
                self.rx_lines.clear()
                self.cond.notify_all()

    # ---------------- Locked transactional serial ----------------
    def _write_only(self, cmd):
        if self.s is None or not self.s.is_open:
            raise RuntimeError("serial closed")
        self.s.write((cmd + "\n").encode())
        with self.cond:
            self.in_flight += 1

    def _query(self, cmd, wait=0.15):
        c = cmd.upper()
        is_xyz = (c == "P2220")
        is_pol = (c == "P2221")
        is_v = c.startswith("M2203") or c.startswith("M2211") or c in ("P2231", "P2233", "P2234", "P2400")
        if is_xyz:
            pred = lambda s: bool(XYZ_RE.search(s))
        elif is_pol:
            pred = lambda s: bool(re.search(r"S(-?[\d.]+)\s+R(-?[\d.]+)\s+H(-?[\d.]+)", s))
        elif is_v:
            pred = lambda s: bool(V_RE.search(s))
        else:
            pred = lambda s: s.lower().startswith("ok") or bool(re.match(r"^E\d+", s))
        with self.cond:
            skip_ok = self.in_flight if not (is_xyz or is_v or is_pol) else 0
            self.rx_lines.clear()
        self._write_only(cmd)
        deadline = time.time() + max(wait, 0.05)
        with self.cond:
            while time.time() < deadline:
                seen_acks = 0
                found_idx = -1
                found_line = None
                for i, line in enumerate(self.rx_lines):
                    low = line.lower()
                    is_plain_ok = low.startswith("ok") and "unreachable" not in low and not V_RE.search(line) and not XYZ_RE.search(line)
                    if is_plain_ok and seen_acks < skip_ok:
                        seen_acks += 1
                        continue
                    if pred(line):
                        found_idx = i
                        found_line = line
                        break
                if found_idx >= 0:
                    for _ in range(found_idx + 1):
                        self.rx_lines.popleft()
                    return {"cmd": cmd, "raw": found_line, "hits": [found_line], "ts": time.time()}
                self.cond.wait(timeout=min(0.015, max(0.001, deadline - time.time())))
        return {"cmd": cmd, "raw": "", "hits": [], "ts": time.time()}

    def query(self, cmd, wait=0.15):
        with self.lock:
            if self.s is None or not self.s.is_open:
                raise RuntimeError("serial closed")
            return self._query(cmd, wait)

    # ---------------- Enable / heartbeat / targets ----------------
    def touch(self, key):
        with self.target_lock:
            self.conn_seen[key] = time.time()

    def liveness_worker(self):
        while True:
            time.sleep(0.2)
            now = time.time()
            dropped = 0
            remaining = 0
            with self.target_lock:
                if self.task_active:
                    continue
                for k in list(self.enabled_conns):
                    if now - self.conn_seen.get(k, 0.0) > HEARTBEAT_TIMEOUT:
                        self.enabled_conns.discard(k)
                        self.conn_seen.pop(k, None)
                        dropped += 1
                if not self.enabled_conns:
                    self.target_R = None
                remaining = len(self.enabled_conns)
            if dropped:
                print("%s ARM_WATCHDOG_TIMEOUT dropped=%d remaining=%d" % (time.strftime("%H:%M:%S"), dropped, remaining), flush=True)

    def set_speed(self, deg_s):
        v = max(SPEED_MIN, min(SPEED_MAX, float(deg_s)))
        with self.lock:
            self.base_deg_s = v
        return {"mode": "speed", "deg_s": round(v, 1)}

    def set_pump_cfg(self, period_ms, max_step, min_step):
        with self.lock:
            self.sw_period = max(0.02, min(0.12, float(period_ms) / 1000.0))
            self.sw_max_step = max(0.5, min(3.0, float(max_step)))
            self.sw_min_step = max(0.15, min(1.0, float(min_step)))
            self.step_acc = 0.0
        return {"mode": "pump_cfg", "period_ms": round(self.sw_period*1000, 1),
                "max_step": self.sw_max_step, "min_step": self.sw_min_step}

    def set_enabled(self, on, key):
        with self.lock:
            with self.target_lock:
                if on:
                    self.enabled_conns.add(key)
                    self.conn_seen[key] = time.time()
                else:
                    self.enabled_conns.discard(key)
                    self.conn_seen.pop(key, None)
                    if not self.enabled_conns and self.task_active:
                        self.task_abort = True   # stop/estop/blur immediately aborts task loop
            if on:
                if self.s is not None and self.s.is_open:
                    xyz = parse_xyz(self._query("P2220", 0.3)["raw"])
                    if xyz:
                        pol = polar_from_xyz(xyz)
                        self.planned_R, self.S = pol["R"], pol["S"]
                with self.target_lock:
                    if len(self.enabled_conns) == 1 or self.target_R is None:
                        self.target_R = self.planned_R
                self.step_acc = 0.0
                self.last_sw_ts = time.time()
            else:
                with self.target_lock:
                    if not self.enabled_conns:
                        self.target_R = None
                self.step_acc = 0.0
            with self.target_lock:
                return key in self.enabled_conns

    def set_target(self, deg, key):
        if self.task_active:
            return {"mode": "refused", "error": "抓放任务执行中，手动拖动暂不响应（可点中止）"}
        if self.s is None or not self.s.is_open:
            raise RuntimeError("serial closed")
        with self.target_lock:
            if key not in self.enabled_conns:
                return {"mode": "refused", "error": "ARM_OFF: enable motion first"}
            now_t = time.time()
            self.conn_seen[key] = now_t
            self.target_R = max(R_MIN, min(R_MAX, float(deg)))
            if self.p_prev_target is not None and self.p_prev_target_ts > 0:
                dtp = max(0.005, min(0.2, now_t - self.p_prev_target_ts))
                v_inst = (self.target_R - self.p_prev_target) / dtp
                self.p_vel = 0.5 * self.p_vel + 0.5 * v_inst
            self.p_prev_target = self.target_R
            self.p_prev_target_ts = now_t
            self.p_last_target_ts = now_t
            self.p_settled = False
            return {"mode": "target", "target_R": round(self.target_R, 2)}

    def signal_drag_end(self):
        with self.target_lock:
            if self.target_R is None:
                self.p_settled = True
                return
            # force settle branch on next pump tick, but allow one tail-seal action
            self.p_last_target_ts = time.time() - 10.0
            self.p_settled = False
            self.p_vel = 0.0

    def air_pump(self, on, key):
        if self.task_active:
            # Manual pump click during an active task: user takes over -> abort motion sequence safely, then apply pump
            self.task_abort = True
        with self.lock:
            if self.s is None or not self.s.is_open:
                raise RuntimeError("serial closed")
            with self.target_lock:
                allowed = key in self.enabled_conns
            if not allowed:
                return {"mode": "refused", "error": "ARM_OFF: enable motion first"}
            cmd = "M2231 V1" if on else "M2231 V0"
            item = self._query(cmd, 0.5)
            state = self._query("P2231", 0.2)
            m = V_RE.search(state["raw"])
            if not on:
                with self.task_lock:
                    self.task_holding = False
                    if self.task_info.get("state") in ("holding", "holding_unverified"):
                        self.task_info.update({"state": "idle", "step": "idle", "holding": False,
                                              "msg": "气泵已手动关闭，已重置为空闲，可继续点选物块", "ts": time.time()})
            return {"mode": "pump", "on": bool(on), "cmd": cmd, "reply": item["raw"],
                    "status": int(m.group(1)) if m else None,
                    "status_raw": state["raw"], "ts": time.time()}

    # ---------------- Real-position anchored velocity servo (P2220 RAM only) ----------------
    def pump_servo(self):
        """Every T seconds: read REAL base angle via P2220 (pure RAM, ~15ms, never touches ADC),
        compute err = target_R - real_R. If |err| < deadband: STOP (no command sent).
        Else push ONE block starting FROM real_R: next_R = real_R + clamp(kp*err*T_lead, +-step_max).
        Because start point is ALWAYS real measured pose and each block duration ~ period T,
        planner queue depth stays <= 1 block (zero historical backlog) and zero software drift.
        On release (DRAG_END / idle): deadband holds naturally because target stops moving.
        """
        with self.lock:
            if self.s is None or not self.s.is_open:
                return
            now = time.time()
            if now - self.last_p_send_ts < self.sv_period * 0.9:
                return
            with self.target_lock:
                if not self.enabled_conns or self.target_R is None:
                    return
                target = self.target_R
            # Query REAL angle (pure RAM P2220) directly inside pump tick
            xyz = parse_xyz(self._query("P2220", 0.06)["raw"])
            now_after = time.time()
            dt = now_after - self.last_p_send_ts if self.last_p_send_ts else self.sv_period
            dt = max(0.03, min(0.2, dt))
            self.last_p_send_ts = now_after
            if not xyz:
                return
            pol = polar_from_xyz(xyz)
            real_R = pol["R"]
            self.last_real_R = real_R
            self.last_real_ts = now_after
            self.S = pol["S"]
            err = target - real_R
            if abs(err) < self.sv_deadband:
                self.sv_settled_once = True
                return
            # velocity command proportional to real error, capped by physical speed limit
            v_des = max(-self.base_deg_s, min(self.base_deg_s, self.sv_kp * err))
            # push from real_R by v_des * horizon (horizon slightly > period to keep continuous motion)
            step = v_des * self.sv_horizon
            step = max(-self.sv_max_step, min(self.sv_max_step, step))
            # avoid tiny sub-threshold pushes that become 0.1-deg segments
            if abs(step) < 0.25:
                step = 0.25 if step > 0 else -0.25
                # only push minimum if error actually exceeds deadband (already checked)
                if abs(err) < 0.4:
                    return
            next_R = round(max(R_MIN, min(R_MAX, real_R + step)), 2)
            feed = int(max(1800, min(4800, self.base_deg_s * 60 * 2.2)))
            self._write_only("G2202 N0 V%.2f F%d" % (next_R, feed))
            self.planned_R = next_R
            self.pump_count += 1
            self.pump_last_ts = now_after

    # ---------------- Low-latency backpressured position stream + tail-seal ----------------
    # ---------------- Two-click Pick & Place task runner ----------------
    def task_snapshot(self):
        with self.task_lock:
            d = dict(self.task_info)
            d["active"] = self.task_active
            d["holding"] = self.task_holding
            # Hard invariant: chassis brake flag can never outlive task_active
            d["base_hold"] = bool(getattr(self, "base_hold", False) and self.task_active)
            return d

    def _set_task(self, **kw):
        with self.task_lock:
            self.task_info.update(kw)
            self.task_info["ts"] = time.time()

    def load_calib(self):
        import os
        if self.calib_cache is not None:
            return self.calib_cache
        p = os.path.join(CONFIG_DIR, "pick_calib.json")
        with open(p, "r", encoding="utf-8") as f:
            self.calib_cache = json.load(f)
        return self.calib_cache

    @staticmethod
    def _fw_radius_from_height(z):
        # Exact port of firmware get_radius_from_height(z) (Marlin_main.cpp:3075)
        if z > 111.70:
            vd = abs(215.87 - z)
            data = 158.8 * 158.8 - vd * vd
            if data <= 0:
                return 1e6
            r = math.sqrt(data) - 33.26
        else:
            vd = abs(z + 20.88)
            data = 225.0 * 225.0 - vd * vd
            if data <= 0:
                return 1e6
            r = math.sqrt(data) - 97.45
        return r - 44.5

    @staticmethod
    def ik_planar_ok(x, y, z):
        """Exact port of firmware inverse_kinematics (Marlin_main.cpp:1825-1952) with EEPROM-read offsets (HO=74.55, FO=56.65).
        NO artificial S<=368 cap; outer reach limited purely by firmware joint/elbow limits."""
        L1, L2, LA, UA = 106.6, 13.2, 142.07, 158.81
        UL, HO, FO = UA / LA, 74.55, 56.65
        x = float(x)
        y = float(y)
        z = float(z)
        z_off = z + HO
        zIn = (z_off - L1) / LA
        s = math.hypot(x, y)
        r_in = ArmSerial._fw_radius_from_height(z_off)
        if (s - FO) < r_in:
            return False, "内圈半径限制 (S-FO=%.0f < %.0f)" % (s - FO, r_in)
        if x < 0.01:
            x = 0.01
        if y == 0:
            angleRot = 90.0
        elif y < 0:
            angleRot = -math.degrees(math.atan(x / y))
        else:
            angleRot = 180.0 - math.degrees(math.atan(x / y))
        sa = math.sin(angleRot / 57.2958)
        if abs(sa) < 1e-6:
            return False, "sin(angleRot)~0"
        xIn = (x / sa - L2 - FO) / LA
        phi = math.degrees(math.atan2(zIn, xIn)) if xIn != 0 else 90.0
        zx = math.hypot(zIn, xIn)
        if zx <= 1e-6:
            return False, "zx~0"
        rightAll = (zx * zx + UL * UL - 1) / (2 * UL * zx)
        if abs(rightAll) > 1.0:
            return False, "超出外展包络(S=%.0f)" % s
        angleRight = math.degrees(math.acos(rightAll)) - phi
        rightAll2 = (zx * zx + 1 - UL * UL) / (2 * zx)
        if abs(rightAll2) > 1.0:
            return False, "余弦超界(S=%.0f)" % s
        angleLeft = math.degrees(math.acos(rightAll2)) + phi
        if math.isnan(angleRot) or math.isnan(angleLeft) or math.isnan(angleRight):
            return False, "NaN"
        if angleLeft > 135.6 or angleLeft < 0.0:
            return False, "下臂角 %.1f 越界[0,135.6] (S=%.0f Z=%.1f)" % (angleLeft, s, z)
        if angleRight > 119.9 or angleRight < 0.0:
            return False, "上臂角 %.1f 越界[0,119.9]" % angleRight
        if angleLeft + angleRight > 170.0 or (180.0 - angleLeft - angleRight) > 151.0:
            return False, "肘张角 %.1f 超151 (S=%.0f Z=%.1f)" % (180.0 - angleLeft - angleRight, s, z)
        return True, "ok"

    def pixel_to_xy(self, u, v, z_surf):
        import numpy as np
        c = self.load_calib()
        Hinv = np.array(c["H_inv"], dtype=float)
        zc, ku, kv = float(c["Z_cal"]), float(c["ku"]), float(c["kv"])
        ue = u + ku * (zc - z_surf)
        ve = v + kv * (zc - z_surf)
        p = Hinv @ np.array([ue, ve, 1.0])
        return float(p[0] / p[2]), float(p[1] / p[2])

    def ray_plane_xy(self, u, v, z_plane_arm):
        """Perspective-free 3D ray intersection using calibrated 3D rigid transform.
        calib_3d_v2.json: P_arm = R @ P_cam + t  (t is camera optical center in arm frame, mm).
        """
        import numpy as np
        cal = vision.cal3d
        Rm = np.array(cal["R"], dtype=float)
        tvec = np.array(cal["t"], dtype=float)
        fx, fy, cx, cy = cal["K"]
        dc = np.array([(float(u) - cx) / fx, (float(v) - cy) / fy, 1.0])
        da = Rm @ dc
        if abs(da[2]) < 1e-6:
            raise RuntimeError("ray parallel to plane")
        O_arm = tvec
        lam = (float(z_plane_arm) - O_arm[2]) / da[2]
        P = O_arm + lam * da
        # Empirical planar anchor offset (mm), measured on reference top-surface placement;
        # recompute for your own mount geometry via tools/calibrate_hand_eye.py if needed.
        scale = (float(z_plane_arm) - float(O_arm[2])) / (-52.0 - float(O_arm[2]))
        return float(P[0]) + 10.4485, float(P[1]) - 9.5503

    # Tool/nozzle-bottom calibration in P2220 coordinate frame, measured directly in side-camera 3D
    # at safe hover P2220=(259.9, 89.0, 22.0): nozzle bottom needed (+50.0, +8.3, -64.5) mm to land on
    # banana top center pixel (285, 348) (main depth d=597.5mm). Hence P2220_contact = deproj(u,v,d) + K_CAL.
    K_CAL = (9.2, 1.3, 80.6)

    def _depth_median_at(self, u, v, r=7):
        if vision is None or not vision.ok:
            return None
        with vision.lock:
            d = vision.data.get("d0")
        if d is None:
            return None
        ui, vi = int(round(float(u))), int(round(float(v)))
        h, w = d.shape[:2]
        if ui < 0 or vi < 0 or ui >= w or vi >= h:
            return None
        patch = d[max(0, vi - r):min(h, vi + r + 1), max(0, ui - r):min(w, ui + r + 1)].astype(float)
        valid = patch[(patch > 120.0) & (patch < 1500.0)]
        if len(valid) < 20:
            return None
        import numpy as _np
        return float(_np.median(valid))

    FLOOR_PLANE_DEFAULT_Z = -220.3

    def _nozzle_xy_from_deproj(self, px_d, py_d):
        """Rotate tool-tip horizontal offset K_CAL.xy with base azimuth R (identical math to original pick_surface_plan)."""
        dx0, dy0 = float(self.K_CAL[0]), float(self.K_CAL[1])
        r_ref = math.degrees(math.atan2(309.9, -97.3))
        r_cur = math.degrees(math.atan2(float(px_d), -float(py_d)))
        xp = yp = 0.0
        for _ in range(2):
            d_ang = math.radians(r_cur - r_ref)
            cd, sd = math.cos(d_ang), math.sin(d_ang)
            dx = dx0 * cd - dy0 * sd
            dy = dx0 * sd + dy0 * cd
            xp = float(px_d) + dx
            yp = float(py_d) + dy
            r_cur = math.degrees(math.atan2(xp, -yp))
        return xp, yp

    def ray_plane_deproj(self, u, v, z_plane_deproj):
        cal = vision.cal3d
        Rm = np.array(cal["R"], dtype=float)
        tvec = np.array(cal["t"], dtype=float)
        fx, fy, cx, cy = cal["K"]
        dc = np.array([(float(u) - cx) / fx, (float(v) - cy) / fy, 1.0])
        da = Rm @ dc
        lam = (float(z_plane_deproj) - float(tvec[2])) / float(da[2])
        return tvec + lam * da, lam

    def sample_surface_z_deproj(self, u, v, r=10):
        """Sample fresh aligned depth d0 in horizontal-surface patch around (u,v) at CLICK TIME (arm not occluding).
        Returns dict(z_med, std, in_frac, n, age) or None. Pure memory read: zero serial traffic, zero motion."""
        if vision is None:
            return None
        with vision.lock:
            dep = vision.data.get("d0")
            dts = float(vision.data.get("d0_ts", 0.0))
        if dep is None or dep.shape != (480, 640):
            return None
        age = time.time() - dts
        if age < 0.0 or age > 1.5:
            return None
        cal = vision.cal3d
        Rm = np.array(cal["R"], dtype=float)
        tvec = np.array(cal["t"], dtype=float)
        fx, fy, cx, cy = cal["K"]
        ui, vi = int(round(float(u))), int(round(float(v)))
        H, W = dep.shape
        if ui < 0 or vi < 0 or ui >= W or vi >= H:
            return None
        x0, x1 = max(0, ui - r), min(W, ui + r + 1)
        y0, y1 = max(0, vi - r), min(H, vi + r + 1)
        sub = dep[y0:y1, x0:x1].astype(float)
        yy, xx = np.mgrid[y0:y1, x0:x1]
        m = (((xx - float(u)) ** 2 + (yy - float(v)) ** 2) <= float(r * r)) & (sub > 200.0) & (sub < 1500.0)
        n = int(np.count_nonzero(m))
        if n < 50:
            return None
        dd = sub[m]
        zarr = dd * (Rm[2, 0] * (xx[m] - cx) / fx + Rm[2, 1] * (yy[m] - cy) / fy + Rm[2, 2]) + tvec[2]
        xarr = dd * (Rm[0, 0] * (xx[m] - cx) / fx + Rm[0, 1] * (yy[m] - cy) / fy + Rm[0, 2]) + tvec[0]
        yarr = dd * (Rm[1, 0] * (xx[m] - cx) / fx + Rm[1, 1] * (yy[m] - cy) / fy + Rm[1, 2]) + tvec[1]
        zmed = float(np.median(zarr))
        in_frac = float(np.count_nonzero(np.abs(zarr - zmed) < 12.0)) / max(1, zarr.size)
        xm, ym = float(np.median(xarr)), float(np.median(yarr))
        a, b, c = self.FLOOR_PLANE_COEF
        floor_pred = a * xm + b * ym + c
        return {"z_med": zmed, "std": float(np.std(zarr)), "in_frac": in_frac, "n": n, "age": age, "floor_pred": floor_pred}

    def resolve_pick_surface_z(self, u, v):
        """Return dict(z_plane, adapted, floor_reject, detail). Fail-open on ambiguity (never block real box due to depth noise)."""
        tn = self._get_tune()
        st = self.sample_surface_z_deproj(u, v, r=10)
        if st is None:
            return {"z_plane": -123.1, "adapted": False, "floor_reject": False, "detail": "no_fresh_depth"}
        dz_fl = st["z_med"] - st["floor_pred"]
        # Geometric floor criterion: surface sits <18mm above fitted ground plane (10cm box top sits ~+98mm above it -> 80mm margin!).
        # Immune to D435 speckle std variation on textured floor (std 1.3~5.8mm observed); opaque box tops cannot be seen through.
        fl_guard = (int(tn.get("floor_click_guard", 1)) == 1
                    and st["n"] >= 80 and st["in_frac"] >= 0.60
                    and -15.0 <= dz_fl <= 18.0)
        if fl_guard:
            return {"z_plane": None, "adapted": False, "floor_reject": True,
                    "detail": "离地高度仅%.1fmm(z_med=%.1f,地面=%.1f)" % (dz_fl, st["z_med"], st["floor_pred"])}
        if (int(tn.get("z_surface_adapt", 1)) == 1
                and st["n"] >= 100 and st["std"] <= 4.5 and st["in_frac"] >= 0.85
                and -142.0 <= st["z_med"] <= -108.0):
            return {"z_plane": round(st["z_med"], 2), "adapted": True, "floor_reject": False,
                    "detail": "z_med=%.2f std=%.2f" % (st["z_med"], st["std"])}
        return {"z_plane": -123.1, "adapted": False, "floor_reject": False,
                "detail": "fallback z_med=%.1f std=%.2f" % (st["z_med"], st["std"])}

    def place_surface_plan(self, u, v, z_plane_override=None):
        """Ground/surface-click placement target.
        Fixes legacy bug: legacy _place_plan used pick_surface_plan which intersects click ray with box-top plane -123.1
        (88~98mm above ground!) pulling ground placement XY 40~75mm INWARD toward camera nadir.
        Here we intersect with measured surface height (or fitted ground plane) -> exact ground point clicked."""
        tn = self._get_tune()
        use_fix = int(tn.get("place_ground_fix", 1)) == 1
        leg = self.pick_surface_plan(u, v)
        if not use_fix:
            return leg[0], leg[1], None, None, -123.1, leg
        a, b, c = self.FLOOR_PLANE_COEF
        cal = vision.cal3d
        Rm = np.array(cal["R"], dtype=float)
        tvec = np.array(cal["t"], dtype=float)
        fx, fy, cx, cy = cal["K"]
        # Closed-form exact ray intersection with fitted ground plane z_dep = a*x + b*y + c
        da = Rm @ np.array([(float(u) - cx) / fx, (float(v) - cy) / fy, 1.0])
        denom = float(da[2]) - a * float(da[0]) - b * float(da[1])
        lam_g = (a * float(tvec[0]) + b * float(tvec[1]) + c - float(tvec[2])) / denom
        pt_g = tvec + lam_g * da
        z_floor_exact = a * float(pt_g[0]) + b * float(pt_g[1]) + c
        z_surf = z_floor_exact
        z_src = "floor_plane_exact"
        is_stack = False
        if z_plane_override is not None:
            z_surf = float(z_plane_override)
            z_src = "override"
            is_stack = abs(z_surf - z_floor_exact) > 28.0
        else:
            st = self.sample_surface_z_deproj(u, v, r=10)
            # Only treat click as elevated stack surface when CLEANLY and CLEARLY above ground (>28mm; ground noise +-8mm).
            # Ground clicks always intersect exact smooth floor plane -> same click pixel gives identical (X,Y,z_place) with ZERO depth-noise XY jitter!
            if (st is not None and st["n"] >= 100 and st["in_frac"] >= 0.65 and st["std"] <= 6.0
                    and (st["z_med"] - st["floor_pred"]) > 28.0 and -190.0 <= st["z_med"] <= -100.0):
                z_surf = st["z_med"]
                z_src = "stack_surface"
                is_stack = True
        pt = (tvec + (float(z_surf) - float(tvec[2])) / float(da[2]) * da) if is_stack else pt_g
        xp, yp = self._nozzle_xy_from_deproj(pt[0], pt[1])
        z_floor_local = a * float(pt[0]) + b * float(pt[1]) + c
        pr_z = tn.get("place_release_z")
        base_pr = -41.5 if pr_z is None else float(pr_z)
        if int(tn.get("place_z_adapt", 1)) == 1 and is_stack:
            z_place = base_pr + (z_surf - z_floor_local)
        else:
            z_place = base_pr
        z_place = max(-45.0, min(42.0, z_place))
        # Stack-aware carry height: never carry lower than release + 14mm
        z_carry_des = max(32.0, z_place + 14.0)
        if self.ik_planar_ok(xp, yp, z_carry_des)[0]:
            z_carry_ok = z_carry_des
        else:
            zc_m = self.max_reachable_z(xp, yp, min(z_carry_des, 55.0), z_low=z_place + 8.0)
            z_carry_ok = float(zc_m) if zc_m is not None else z_carry_des
        return float(xp), float(yp), float(z_place), float(z_carry_ok), float(z_surf), leg

    def pick_surface_plan(self, u, v, z_plane=None):
        """Return (X_p2220, Y_p2220, z_goal_press, z_hover, d_mm, z_surf_arm).
        Maps surface pixel (u, v) to exact P2220 target of the physical suction nozzle via differential anchor.
        Optional z_plane overrides nominal -123.1 box-top plane with measured click-time box-top height.
        """
        import numpy as np
        z_plane_deproj = -123.1 if z_plane is None else float(z_plane)
        dz0 = float(self.K_CAL[2])
        pt_deproj, lam = self.ray_plane_deproj(u, v, z_plane_deproj)
        d_mm = float(lam)
        xp, yp = self._nozzle_xy_from_deproj(pt_deproj[0], pt_deproj[1])
        tn_k = self._get_tune()
        xp += float(tn_k.get("kcal_dx", 0.0))
        yp += float(tn_k.get("kcal_dy", 0.0))
        x_p, y_p = float(xp), float(yp)
        z_contact = float(pt_deproj[2]) + dz0
        z_goal = max(-58.0, min(-46.0, z_contact - 12.0))   # 12mm spring seal compression
        z_hover = min(-10.0, z_contact + 22.0)              # 22mm above surface before pressing
        return x_p, y_p, z_goal, z_hover, d_mm, z_contact

    def max_reachable_z(self, x, y, z_prefer, z_low=-45.0):
        if self.ik_planar_ok(x, y, z_prefer)[0]:
            return z_prefer
        lo, hi = z_low, z_prefer
        if not self.ik_planar_ok(x, y, lo)[0]:
            return None
        for _ in range(12):
            mid = 0.5 * (lo + hi)
            if self.ik_planar_ok(x, y, mid)[0]:
                lo = mid
            else:
                hi = mid
        return round(lo, 2)

    def lift_to_cruise(self, z_target, feed=2200):
        cx, cy, cz = self._t_pxyz()
        zz = self.max_reachable_z(cx, cy, z_target, cz)
        if zz is not None and zz > cz + 1.0:
            self._move_xyz(cx, cy, zz, feed, tol=2.0, timeout=15.0)

    def _t_q(self, cmd, wait=0.5):
        with self.lock:
            if self.s is None or not self.s.is_open:
                raise RuntimeError("serial closed")
            return self._query(cmd, wait)

    def _t_pxyz(self):
        raw = self._t_q("P2220", 0.25).get("raw", "")
        xyz = parse_xyz(raw)
        if not xyz:
            raise RuntimeError("P2220 no reply")
        return float(xyz["X"]), float(xyz["Y"]), float(xyz["Z"])

    def _t_tip(self):
        raw = self._t_q("P2233", 0.25).get("raw", "")
        m = re.search(r"V(\d+)", raw)
        return int(m.group(1)) if m else 0

    def _t_check_abort(self):
        if self.task_abort:
            raise RuntimeError("__TASK_ABORT__")
        # also abort if no connection is enabled (user pressed stop / estop / blur)
        with self.target_lock:
            if not self.enabled_conns:
                raise RuntimeError("__TASK_ABORT__")

    def _move_xyz(self, x, y, z, feed, tol=2.2, timeout=15.0, stop_on_tip=False):
        ok, why = self.ik_planar_ok(x, y, z)
        if not ok:
            raise RuntimeError("target unreachable (%s) X=%.1f Y=%.1f Z=%.1f" % (why, x, y, z))
        self._t_q("G90", 0.3)
        t0 = time.time()
        with self.lock:
            self._write_only("G0 X%.2f Y%.2f Z%.2f F%d" % (x, y, z, int(feed)))
        while time.time() - t0 < timeout:
            self._t_check_abort()
            time.sleep(0.06)
            try:
                cx, cy, cz = self._t_pxyz()
            except Exception:
                continue
            if stop_on_tip and self._t_tip() == 1:
                return cz, True
            dist = math.sqrt((cx - x) ** 2 + (cy - y) ** 2 + (cz - z) ** 2)
            if dist <= tol:
                return cz, False
        raise RuntimeError("G0 move timeout to X=%.1f Y=%.1f Z=%.1f" % (x, y, z))

    def _probe_down(self, x, y, z_min, feed=600, step_mm=2.5):
        # descend step by step; stop immediately on tip contact P2233==1 or safety floor z_min
        t_start = time.time()
        while time.time() - t_start < 30.0:
            self._t_check_abort()
            cx, cy, cz = self._t_pxyz()
            if self._t_tip() == 1:
                return cz, True
            z_next = max(z_min, cz - step_mm)
            ok_step, _ = self.ik_planar_ok(x, y, z_next)
            if not ok_step:
                return cz, False   # reached IK workspace lower envelope, stop gently
            self._t_q("G90", 0.3)
            with self.lock:
                self._write_only("G0 X%.2f Y%.2f Z%.2f F%d" % (x, y, z_next, int(feed)))
            # wait this small step (up to 3s), polling tip frequently
            t_step = time.time()
            while time.time() - t_step < 3.0:
                self._t_check_abort()
                time.sleep(0.05)
                if self._t_tip() == 1:
                    return self._t_pxyz()[2], True
                try:
                    nx, ny, nz = self._t_pxyz()
                except Exception:
                    continue
                if abs(nz - z_next) < 1.2:
                    break
            cx2, cy2, cz2 = self._t_pxyz()
            if cz2 <= z_min + 0.6:
                return cz2, (self._t_tip() == 1)
        raise RuntimeError("probe_down timeout")

    def snap_pick_uv(self, u, v):
        """v1239: snap an off-center click on a box top to the box's refined metric top-face center.
        Safety invariants:
          - Bare floor clicks (floor_reject=True) are NEVER snapped to a nearby box; floor guard still fires first.
          - Only snaps to reachable, complete depth-detected boxes within pick_snap_radius_px.
          - Snapped target must pass its own floor_reject and IK checks, else falls back to original click.
        Returns (u_final, v_final, zres, meta)."""
        u_in, v_in = float(u), float(v)
        zres0 = self.resolve_pick_surface_z(u_in, v_in)
        meta = {"snapped": False, "u_in": round(u_in, 1), "v_in": round(v_in, 1), "snap_shift_px": 0.0}
        if zres0.get("floor_reject"):
            meta["reason"] = "floor_reject_no_snap"
            return u_in, v_in, zres0, meta
        tn = self._get_tune()
        if int(tn.get("pick_center_snap", 1)) != 1:
            meta["reason"] = "snap_disabled"
            return u_in, v_in, zres0, meta
        snap_r = float(tn.get("pick_snap_radius_px", 45.0))
        if snap_r <= 0.0:
            meta["reason"] = "snap_radius_zero"
            return u_in, v_in, zres0, meta
        try:
            db = self.depth_boxes_plan()
        except Exception as e:
            meta["reason"] = "depth_boxes_err:" + str(e)[:40]
            return u_in, v_in, zres0, meta
        if not db or not db.get("ok"):
            meta["reason"] = ("depth_boxes_stale:" + str(db.get("frame_age_s")) if (db and db.get("stale")) else "depth_boxes_unavailable")
            if db and db.get("frame_age_s") is not None:
                meta["frame_age_s"] = db.get("frame_age_s")
            return u_in, v_in, zres0, meta
        try:
            db_age = time.time() - float(db.get("frame_ts") or 0.0)
        except Exception:
            db_age = 1e9
        if db_age < -0.2 or db_age > 1.5:
            meta["reason"] = "depth_boxes_stale_age_guard"
            meta["frame_age_s"] = round(db_age, 3)
            return u_in, v_in, zres0, meta
        best = None
        best_d = 1e9
        for b in db.get("boxes") or []:
            if not b.get("reachable"):
                continue
            d = math.hypot(u_in - float(b["u"]), v_in - float(b["v"]))
            # Inside box pixel footprint (generous for rotated/foreshortened boxes even if complete=False) AND within snap radius
            in_fp = (abs(u_in - float(b["u"])) <= 0.65 * float(b.get("w", 100)) + 6.0
                     and abs(v_in - float(b["v"])) <= 0.65 * float(b.get("h", 90)) + 6.0)
            if (d <= snap_r and (b.get("complete") or in_fp)) and d < best_d:
                best_d = d
                best = b
        if best is None:
            meta["reason"] = "no_box_within_radius"
            return u_in, v_in, zres0, meta
        uc, vc = float(best["u"]), float(best["v"])
        if math.hypot(uc - u_in, vc - v_in) < 0.3:
            meta["reason"] = "already_at_center"
            return u_in, v_in, zres0, meta
        try:
            zres_c = self.resolve_pick_surface_z(uc, vc)
            if zres_c.get("floor_reject"):
                meta["reason"] = "snapped_center_floor_reject"
                return u_in, v_in, zres0, meta
            xp, yp, zg, zh, _dm, _zc = self.pick_surface_plan(uc, vc, z_plane=zres_c["z_plane"])
            for zz in (30.0, zh, zg):
                ok_ik, _why = self.ik_planar_ok(xp, yp, zz)
                if not ok_ik:
                    meta["reason"] = "snapped_target_ik_reject"
                    return u_in, v_in, zres0, meta
        except Exception as e:
            meta["reason"] = "snap_verify_err:" + str(e)[:40]
            return u_in, v_in, zres0, meta
        meta.update({"snapped": True, "u_in": round(u_in, 1), "v_in": round(v_in, 1),
                     "u_snap": round(uc, 1), "v_snap": round(vc, 1),
                     "snap_shift_px": round(best_d, 1), "center_method": best.get("center_method", "unknown")})
        return uc, vc, zres_c, meta

    def start_pick(self, u, v, key):
        # Depth surface measurement happens BEFORE arm moves (arm at standby unoccluding target); pure read, no serial.
        u_orig, v_orig = float(u), float(v)
        try:
            u, v, zres, snap_meta = self.snap_pick_uv(u_orig, v_orig)
        except Exception:
            u, v, snap_meta = u_orig, v_orig, {"snapped": False, "reason": "snap_exc_fallback"}
            try:
                zres = self.resolve_pick_surface_z(u, v)
            except Exception:
                zres = {"z_plane": -123.1, "adapted": False, "floor_reject": False, "detail": "depth_err_fallback"}
        if zres["floor_reject"]:
            print("%s PREFLIGHT_FLOOR_REJECT u=%.1f v=%.1f %s" % (time.strftime("%H:%M:%S"), u, v, zres["detail"]), flush=True)
            return {"mode": "task_ack", "ok": False,
                    "error": "深度预检：该点高度贴合地面而非物块顶面（%s），请点击物块顶面中心" % zres["detail"]}
        try:
            Xt, Yt, z_goal, z_hover, d_mm, z_surf = self.pick_surface_plan(u, v, z_plane=zres["z_plane"])
        except Exception as e:
            return {"mode": "task_ack", "ok": False, "error": "坐标解算失败：" + str(e)[:80]}
        for zz, tag in ((30.0, "高空巡航"), (z_hover, "预压悬停"), (z_goal, "下探压紧")):
            ok_ik, why_ik = self.ik_planar_ok(Xt, Yt, zz)
            if not ok_ik:
                return {"mode": "task_ack", "ok": False,
                        "error": "该位置%s超出机械臂可达范围（X=%.0f Y=%.0f Z=%.0f，%s），请把盒子往机械臂旁挪近一些（距臂 14~30cm 最稳）" % (tag, Xt, Yt, zz, why_ik)}
        with self.task_lock:
            if self.task_active:
                return {"mode": "task_ack", "ok": False, "error": "任务正在执行中"}
            if self.task_holding or self.task_info.get("state") in ("holding", "holding_unverified"):
                return {"mode": "task_ack", "ok": False, "error": "机械臂当前标记为吸着物块：若空吸未吸住，请点「手动气泵」关一次泵即可解锁；若已吸住请点第 2 下放置位置"}
            self.task_active = True
            self.base_hold = True
            self.task_abort = False
        with self.target_lock:
            self.enabled_conns.add(key)
            self.conn_seen[key] = time.time()
            self._active_task_key = key
        print("%s PICK_SURFACE_Z u=%.1f v=%.1f plane=%.2f adapted=%s %s" % (
            time.strftime("%H:%M:%S"), u, v, float(zres["z_plane"]), zres["adapted"], zres["detail"]), flush=True)
        if snap_meta.get("snapped"):
            print("%s PICK_CENTER_SNAP_V1239 in=(%.1f,%.1f) -> snap=(%.1f,%.1f) shift=%.1fpx (%s)" % (
                time.strftime("%H:%M:%S"), u_orig, v_orig, u, v, snap_meta.get("snap_shift_px", 0.0), snap_meta.get("center_method", "")), flush=True)
        self._set_task(pick_px=[round(u, 1), round(v, 1)], place_px=None, z_contact=None, p231=None,
                       u_in=round(u_orig, 1), v_in=round(v_orig, 1), center_snapped=bool(snap_meta.get("snapped")),
                       z_surf_deproj=round(float(zres["z_plane"]), 2), z_adapted=bool(zres["adapted"]),
                       lift_verified=False, state="running", step="lift", msg="开始抓取：预抽真空并移向目标…")
        plan_args = (float(Xt), float(Yt), float(z_goal), float(z_hover), float(zres["z_plane"]))
        self.task_thread = threading.Thread(target=self._run_pick_safe, args=(float(u), float(v), plan_args), daemon=True)
        self.task_thread.start()
        return {"mode": "task_ack", "ok": True, "action": "pick"}

    def _finish_motion_state(self):
        # sync pump reference to real pose and latch silence so base pump never jumps
        try:
            x, y, z = self._t_pxyz()
            r_real = math.degrees(math.atan2(x, -y))
            with self.lock:
                self.planned_R = r_real
                self.S = math.hypot(x, y)
            with self.target_lock:
                self.target_R = r_real
                self.p_settled = True
                self.p_vel = 0.0
                self.p_last_target_ts = 0.0
        except Exception:
            pass

    def _handle_pick_error(self, es):
        # Only called from _run_pick_safe / _run_pick_xy_safe. A pick only starts when not holding,
        # so an aborted pick never carries a verified box; never let stale holding lock out next pick.
        self.task_active = False
        self.base_hold = False
        with self.task_lock:
            self.task_holding = False
        if es != "__TASK_ABORT__":
            # Motion fault before verified lift: vent pump so holding state never lies to subsequent logic
            try:
                self._t_q("M2231 V0", 0.4)
            except Exception:
                pass
            self._set_task(holding=False, lift_verified=False)
        self._finish_motion_state()
        if es == "__TASK_ABORT__":
            self._set_task(state="aborted", step="aborted", holding=False,
                           msg="已中止抓取（未吸住核验，已清除携物标记；气泵保持原状态防万一挂盒，若空吸可点气泵关泵）")
        else:
            self._set_task(state="error", step="error", msg="抓取中断：" + es[:120])

    def _run_pick_safe(self, u, v, plan=None):
        try:
            if plan is not None:
                Xt, Yt, z_goal, z_hover, z_surf_d = plan
                self._run_pick_core(Xt, Yt, u, v, z_goal, z_hover=z_hover, z_surf_deproj=z_surf_d)
            else:
                self._run_pick(u, v)
        except Exception as e:
            self._handle_pick_error(str(e))

    def _wait_phys_z(self, z_goal, timeout=12.0):
        """Poll P2220 until it stabilizes at z_goal (guards against planner-queue early return)."""
        t0 = time.time()
        last_z = None
        stable = 0
        while time.time() - t0 < timeout:
            self._t_check_abort()
            time.sleep(0.18)
            try:
                _, _, cz = self._t_pxyz()
            except Exception:
                continue
            if abs(cz - z_goal) <= 1.2:
                if last_z is not None and abs(cz - last_z) < 0.4:
                    stable += 1
                    if stable >= 2:
                        return cz
                else:
                    stable = 0
            last_z = cz
        _, _, cz = self._t_pxyz()
        return cz

    def _descend_to_z(self, x, y, z_from, z_goal, step_mm=3.0, feed=900):
        """Descend using small G2204 relative steps (bridge MOVE_RE requires F1000) to guarantee full travel."""
        steps = []
        zr = z_from
        while zr > z_goal + 0.3:
            s = max(-5.0, z_goal - zr)
            steps.append(s)
            zr += s
        for s in steps:
            self._t_check_abort()
            # use internal _query with F1000 exact string accepted by firmware
            self._t_q("G90", 0.2)
            # relative G2204 must run in relative mode: G2204 itself sets relative_mode internally per firmware source
            r = self._t_q("G2204 Z%.2f F1000" % s, 0.6)
        # verify actual physical Z settled
        return self._wait_phys_z(z_goal, timeout=10.0)

    def _pump_direct(self, on):
        """Fast task-internal pump switch (serial owned by task, ack_seq counted).
        Pump power is NOT verified holding: pre-pumping turns pump on before a box is attached.
        task_holding is set True only by verified lift and cleared explicitly on release/giveup/abort."""
        cmd = "M2231 V1" if on else "M2231 V0"
        return self._t_q(cmd, 0.5)

    def _update_tel_xyz_cache(self, x, y, z):
        xyz_d = {"X": round(x, 2), "Y": round(y, 2), "Z": round(z, 2)}
        with self.lock:
            c = dict(self.tel_cache or {})
            c["xyz"] = xyz_d
            c["polar"] = polar_from_xyz(xyz_d)
            c["ts"] = time.time()
            self.tel_cache = c

    def _g0_wait(self, x, y, z, feed, timeout=12.0, tag="move", tol=2.5):
        """Single smooth G0 + M400 physical-stepper barrier.
        During physical motion ZERO serial queries are sent (prevents MCU 64B RX overflow).
        Waits for 3 acks (G90, G0, M400); M400 ok arrives after stepper.synchronize() (physical stop).
        Keeps heartbeat alive for enabled keys without re-adding removed ones."""
        ok_ik, why_ik = self.ik_planar_ok(x, y, z)
        if not ok_ik:
            raise RuntimeError("目标不可达 (%s) X=%.1f Y=%.1f Z=%.1f" % (why_ik, x, y, z))
        # Initial position read while bus is idle (previous move already M400-synced)
        try:
            cx0, cy0, cz0 = self._t_pxyz()
            self._update_tel_xyz_cache(cx0, cy0, cz0)
        except Exception:
            cx0, cy0, cz0 = x, y, z
        dist = math.sqrt((x - cx0) ** 2 + (y - cy0) ** 2 + (z - cz0) ** 2)
        if dist < 0.6:
            return (cx0, cy0, cz0)

        g0_cmd = "G0 X%.2f Y%.2f Z%.2f F%d" % (float(x), float(y), float(z), int(feed))
        timeout = min(35.0, max(float(timeout), (dist / (max(600.0, float(feed)) / 60.0)) * 2.3 + 3.5))
        with self.lock:
            if self.s is None or not self.s.is_open:
                raise RuntimeError("serial closed")
            # Drain any straggler ack from pre-task telemetry naturally BEFORE recording s0
            with self.cond:
                t_drain = time.time()
                while self.in_flight > 0 and time.time() - t_drain < 1.5:
                    self.cond.wait(timeout=0.05)
                s0 = self.ack_seq
                self._batch_err_lines = []
            self._write_only("G90")
            self._write_only(g0_cmd)
            self._write_only("M400")

        t0 = time.time()
        last_touch = 0.0
        timed_out = False
        while True:
            now = time.time()
            # Abort responsiveness + heartbeat keepalive (touch only existing enabled keys)
            self._t_check_abort()
            if now - last_touch > 0.15:
                last_touch = now
                with self.target_lock:
                    keys = list(self.enabled_conns)
                    tk = getattr(self, "_active_task_key", None)
                    if tk is not None and tk not in keys:
                        keys.append(tk)
                for k in keys:
                    self.touch(k)
            with self.cond:
                done = (self.ack_seq >= s0 + 3 and self.in_flight == 0)
                errs = list(self._batch_err_lines) if self._batch_err_lines is not None else []
                if done:
                    self._batch_err_lines = None
                    break
                remaining = timeout - (now - t0)
                if remaining <= 0:
                    timed_out = True
                    self._batch_err_lines = None
                    break
                self.cond.wait(timeout=min(0.06, max(0.01, remaining)))

        # Drain any tiny trailing whitespace/lines
        time.sleep(0.03)
        cx = cy = cz = None
        try:
            cx, cy, cz = self._t_pxyz()
            self._update_tel_xyz_cache(cx, cy, cz)
        except Exception:
            pass

        if errs:
            raise RuntimeError("固件拒绝运动(%s)：%s" % (tag, errs[0][:50]))
        if timed_out:
            if cx is not None and math.sqrt((cx - x) ** 2 + (cy - y) ** 2 + (cz - z) ** 2) <= tol:
                return (cx, cy, cz)
            raise RuntimeError("运动超时(%s) target Z=%.1f cur Z=%s" % (tag, z, ("%.1f" % cz) if cz is not None else "?"))
        if cx is None:
            raise RuntimeError("运动后位置读取失败(%s)" % tag)
        return (cx, cy, cz)

    OBS_STANDBY = (175.0, -130.0, 32.0)
    TUNE_DEFAULTS = {
        "direct_press": 3,      # mode 3: 3D diagonal to low hover -> short press (v1238 verified 5.6~6.8s from standby, 0 retries)
        "direct_place": 3,      # mode 3: diagonal to pre-release -> gentle release (v1238 verified ~6.9s incl obs return)
        "press_feed": 2000,     # F for press segment (mm/min): 2000 tested 7/7 first-try seal; >=2600 causes seal bounce/retries!
        "place_feed": 2100,     # F for place lower segment (mm/min)
        "press_hold_s": 0.80,   # vacuum hold after press before lift (0.80s for reliable paper-box vacuum build)
        "release_wait_s": 0.45, # pump-off vent time before lift clear (full vent so cup does not stick)
        "lift_feed": 18000,     # stage-2 fast climb feed AFTER gentle peel (escapes firmware tiny-segment speed ceiling)
        "peel_feed": 7000,      # stage-1 gentle peel-off feed (keeps vacuum seal from breakaway yank)
        "peel_lift_mm": 22.0,   # pick stage-1 peel height in mm before fast climb (place uses 15mm peel)
        "cruise_feed": 22000,   # high horizontal/diagonal cruise feed (F=22000 proven 0.0mm lost-step error in air test)
        "z_hover_off": 9.0,     # hover height above contact surface (mm) (z_h_low = z_contact + 9, >=9mm clearance above box top)
        "z_place_off": 4.0,     # place height offset relative to zc (mm)
        "place_cruise_z": 38.0, # cruise Z during place approach,
        "place_release_z": -41.5, # absolute P2220 Z for pump release (spring UNCOMPRESSED, no spring pop!)
        "no_obs_return": 0,   # 1: after place, lift vertically and stay (skip empty return to obs standby)
        "z_surface_adapt": 1,   # pick: adapt ray-plane intersection & press Z to measured horizontal box-top depth at click
        "floor_click_guard": 1, # pick: instant refuse if clicked patch is flat bare floor (within floor plane +-7mm, std<=3.5)
        "place_ground_fix": 1,  # place: intersect click ray with actual ground/surface height instead of box-top -123.1 plane (fixes 40~75mm inward pull!)
        "place_z_adapt": 1,     # place: small release Z offset following local ground/surface height (ground stays ~-41.5, stacking lifts automatically)
        "kcal_dx": 0.0,         # optional global XY fine trim added to nozzle XY target (mm); default 0.0 keeps K_CAL unchanged
        "kcal_dy": 0.0,         # optional global XY fine trim (mm); default 0.0
        "pick_center_snap": 1,  # v1239: snap off-center clicks inside a depth-detected box to true top-face center (works in total darkness, no YOLO needed)
        "pick_snap_radius_px": 45.0,  # max pixel distance from click to detected box center to allow snapping (floor clicks are NEVER snapped)
        "place_verify_check": 1,  # v1239: after place & return to observation standby, verify via fresh depth that box actually arrived at target (catches transit slip-drop!)
        "pick_max_retries": 1,      # max auto re-picks after first failure (1 => at most 2 total attempts, each re-locates target)
    }
    FLOOR_PLANE_COEF = (0.02393, 0.0068, -228.19)  # z_dep = a*X_dep + b*Y_dep + c (RANSAC refit after 12:35 camera tilt, std 1.85mm on 222k inliers)

    def _get_tune(self):
        if "tune" not in self.__dict__:
            self.tune = dict(self.TUNE_DEFAULTS)
        return self.tune

    def _get_place_comp(self):
        if "place_comp" not in self.__dict__:
            self.place_comp = [0.0, 0.0]
        return self.place_comp

    def _uv_from_p2220_xy(self, x, y, z_plane_deproj=-123.1):
        """Inverse of pick_surface_plan XY mapping (approx via pixel search-free analytic Jacobian)."""
        import numpy as np
        cal = vision.cal3d
        Rm = np.array(cal["R"], dtype=float)
        tvec = np.array(cal["t"], dtype=float)
        fx, fy, cx, cy = cal["K"]
        # Find (u,v) by 3-step Newton / damped fixed-point using pick_surface_plan as forward map
        u, v = 320.0, 350.0
        for _ in range(8):
            xp, yp, *_ = self.pick_surface_plan(u, v)
            ex, ey = x - xp, y - yp
            if math.hypot(ex, ey) < 0.05:
                break
            eps = 2.0
            xa, ya, *_ = self.pick_surface_plan(u + eps, v)
            xb, yb, *_ = self.pick_surface_plan(u, v + eps)
            j11, j21 = (xa - xp) / eps, (ya - yp) / eps
            j12, j22 = (xb - xp) / eps, (yb - yp) / eps
            det = j11 * j22 - j12 * j21
            if abs(det) < 1e-6:
                break
            u += (j22 * ex - j12 * ey) / det
            v += (-j21 * ex + j11 * ey) / det
        return float(u), float(v)

    def start_pick_xy(self, xt, yt, key):
        u, v = self._uv_from_p2220_xy(xt, yt)
        with self.task_lock:
            if self.task_active:
                return {"mode": "task_ack", "ok": False, "error": "任务正在执行中"}
            if self.task_holding or self.task_info.get("state") in ("holding", "holding_unverified"):
                return {"mode": "task_ack", "ok": False, "error": "机械臂当前已吸着物块，请先放置或手动关泵"}
            zc = -42.5
            z_goal = max(-58.0, min(-46.0, zc - 12.0))
            for zz in (28.0, z_goal):
                ok_ik, why_ik = self.ik_planar_ok(xt, yt, zz)
                if not ok_ik:
                    return {"mode": "task_ack", "ok": False,
                            "error": "XY目标不可达 (X=%.1f Y=%.1f Z=%.1f: %s)" % (xt, yt, zz, why_ik)}
            self.task_active = True
            self.base_hold = True
            self.task_abort = False
        with self.target_lock:
            self.enabled_conns.add(key)
            self.conn_seen[key] = time.time()
            self._active_task_key = key
        self._set_task(pick_px=[round(u, 1), round(v, 1)], place_px=None, z_contact=None,
                       lift_verified=False, state="running", step="lift", msg="开始抓取(XY直达)…")
        self.task_thread = threading.Thread(target=self._run_pick_xy_safe,
                                           args=(float(xt), float(yt), float(u), float(v), z_goal), daemon=True)
        self.task_thread.start()
        return {"mode": "task_ack", "ok": True, "action": "pick_xy"}

    def _run_pick_xy_safe(self, xt, yt, u, v, z_goal):
        try:
            self._run_pick_core(xt, yt, u, v, z_goal)
        except Exception as e:
            self._handle_pick_error(str(e))

    def start_place_xy(self, xd, yd, key):
        with self.task_lock:
            if self.task_active:
                return {"mode": "task_ack", "ok": False, "error": "任务正在执行中"}
            if self.task_info.get("state") not in ("holding", "holding_unverified") and not self.task_holding:
                return {"mode": "task_ack", "ok": False, "error": "当前未处于已抓取状态，请先抓取"}
            zc = self.task_info.get("z_contact")
            if zc is None:
                zc = -54.0
        comp = self._get_place_comp()
        xt, yt = float(xd) + comp[0], float(yd) + comp[1]
        pr_z = self._get_tune().get("place_release_z")
        if pr_z is not None:
            z_place = max(-45.0, min(15.0, float(pr_z)))
        else:
            z_place = max(-55.0, min(25.0, float(zc) + float(self._get_tune().get("z_place_off", 4.0))))
        z_carry_ok = float(self._get_tune().get("place_cruise_z", 38.0))
        if not self.ik_planar_ok(xt, yt, z_place)[0] or not self.ik_planar_ok(xt, yt, z_carry_ok)[0]:
            return {"mode": "task_ack", "ok": False, "error": "放置XY目标不可达 (X=%.1f Y=%.1f)" % (xt, yt)}
        with self.task_lock:
            if self.task_active:
                return {"mode": "task_ack", "ok": False, "error": "任务正在执行中"}
            self.task_active = True
            self.base_hold = True
            self.task_abort = False
        self._set_task(place_px=None, state="placing", step="approach", msg="开始放置(XY直达)…")
        with self.target_lock:
            self.enabled_conns.add(key)
            self.conn_seen[key] = time.time()
            self._active_task_key = key
        self.task_thread = threading.Thread(target=self._run_place_safe,
                                           args=(xt, yt, z_place, z_carry_ok), daemon=True)
        self.task_thread.start()
        return {"mode": "task_ack", "ok": True, "action": "place_xy"}

    def _g0_batch(self, moves, timeout=15.0, tag="batch", tol=2.8):
        """Queue 1..2 consecutive G0 moves in ONE firmware command batch + single M400 physical barrier.
        Firmware planner executes segments back-to-back without stopping at intermediate waypoints,
        eliminating per-segment accel/decel + fixed command overhead (~1.5-2s saved per merged pair).
        Batch size is strictly <= 4 commands (G90 + up to 2 G0 + M400) -> far below ~7-8 cmd_queue limit."""
        if not moves or len(moves) > 2:
            raise RuntimeError("moves count must be 1 or 2")
        for (mx, my, mz, _mf) in moves:
            ok_ik, why_ik = self.ik_planar_ok(mx, my, mz)
            if not ok_ik:
                raise RuntimeError("批目标不可达(%s, %s) X=%.1f Y=%.1f Z=%.1f" % (tag, why_ik, mx, my, mz))
        try:
            cx0, cy0, cz0 = self._t_pxyz()
            self._update_tel_xyz_cache(cx0, cy0, cz0)
        except Exception:
            cx0, cy0, cz0 = moves[0][0], moves[0][1], moves[0][2]

        # Total distance across segments to check already-at-goal fast exit
        tx, ty, tz, _ = moves[-1]
        if len(moves) == 1:
            dist = math.sqrt((tx - cx0) ** 2 + (ty - cy0) ** 2 + (tz - cz0) ** 2)
            if dist < 0.6:
                return (cx0, cy0, cz0)

        total_d = 0.0
        px_t, py_t, pz_t = cx0, cy0, cz0
        min_f = min(max(600.0, float(m[3])) for m in moves)
        for (mx, my, mz, mf) in moves:
            total_d += math.sqrt((mx - px_t) ** 2 + (my - py_t) ** 2 + (mz - pz_t) ** 2)
            px_t, py_t, pz_t = mx, my, mz
        timeout = min(35.0, max(float(timeout), (total_d / (min_f / 60.0)) * 2.3 + 3.5))
        n_cmds = 1 + len(moves) + 1  # G90 + N G0 + M400  (3 or 4 acks expected)
        with self.lock:
            if self.s is None or not self.s.is_open:
                raise RuntimeError("serial closed")
            with self.cond:
                t_drain = time.time()
                while self.in_flight > 0 and time.time() - t_drain < 1.5:
                    self.cond.wait(timeout=0.05)
                s0 = self.ack_seq
                self._batch_err_lines = []
            self._write_only("G90")
            for (mx, my, mz, mf) in moves:
                self._write_only("G0 X%.2f Y%.2f Z%.2f F%d" % (float(mx), float(my), float(mz), int(mf)))
            self._write_only("M400")

        t0 = time.time()
        last_touch = 0.0
        timed_out = False
        while True:
            now = time.time()
            self._t_check_abort()
            if now - last_touch > 0.15:
                last_touch = now
                with self.target_lock:
                    keys = list(self.enabled_conns)
                    tk = getattr(self, "_active_task_key", None)
                    if tk is not None and tk not in keys:
                        keys.append(tk)
                for k in keys:
                    self.touch(k)
            with self.cond:
                done = (self.ack_seq >= s0 + n_cmds and self.in_flight == 0)
                errs = list(self._batch_err_lines) if self._batch_err_lines is not None else []
                if done:
                    self._batch_err_lines = None
                    break
                remaining = timeout - (now - t0)
                if remaining <= 0:
                    timed_out = True
                    self._batch_err_lines = None
                    break
                self.cond.wait(timeout=min(0.06, max(0.01, remaining)))

        time.sleep(0.03)
        cx = cy = cz = None
        try:
            cx, cy, cz = self._t_pxyz()
            self._update_tel_xyz_cache(cx, cy, cz)
        except Exception:
            pass
        if errs:
            raise RuntimeError("固件拒绝运动(%s)：%s" % (tag, errs[0][:50]))
        if timed_out:
            if cx is not None and math.sqrt((cx - tx) ** 2 + (cy - ty) ** 2 + (cz - tz) ** 2) <= max(tol, 3.5):
                return (cx, cy, cz)
            raise RuntimeError("批运动超时(%s)" % tag)
        if cx is None:
            raise RuntimeError("批运动后位置读取失败(%s)" % tag)
        return (cx, cy, cz)

    def _z_to(self, z_target, timeout=12.0, tag="zmove"):
        """Closed-loop Z move using small G2204 Z F1000 steps paced against real P2220.Z.
        Never accumulates blind relative steps, so planner queue backlog cannot cause overpress or underlift."""
        t0 = time.time()
        cz = None
        stable = 0
        while time.time() - t0 < timeout:
            self._t_check_abort()
            try:
                _, _, cz = self._t_pxyz()
            except Exception:
                time.sleep(0.1)
                continue
            err = float(z_target) - float(cz)
            if abs(err) <= 0.9:
                stable += 1
                if stable >= 4:
                    return cz
                time.sleep(0.14)
                continue
            stable = 0
            s = max(-4.0, min(4.0, err))
            r = self._t_q("G2204 Z%.2f F1000" % s, 0.35)
            raw = r.get("raw", "")
            if raw.startswith("E") or "unreachable" in raw.lower():
                print("%s Z_TO %s hit firmware limit at cz=%.2f target=%.2f raw=%s" % (time.strftime("%H:%M:%S"), tag, cz, z_target, raw[:60]), flush=True)
                break
            time.sleep(0.14)
        try:
            _, _, cz = self._t_pxyz()
        except Exception:
            pass
        return cz

    def _get_main_bgr(self, after_ts=0.0, timeout=0.6):
        """Return (bgr_copy, ts) from VisionAssist main camera cache (never touches serial)."""
        if vision is None:
            return None, 0.0
        t0 = time.time()
        while time.time() - t0 < timeout:
            with vision.lock:
                bgr = vision.data.get("c0")
                ts = float(vision.data.get("c0_ts", 0.0))
            if bgr is not None and (after_ts <= 0.0 or ts >= after_ts):
                return bgr.copy(), ts
            time.sleep(0.04)
        with vision.lock:
            bgr = vision.data.get("c0")
        return (bgr.copy(), ts) if bgr is not None else (None, 0.0)

    def _depth_ring_zstats(self, u_c, v_c, r_in=30, r_out=52):
        if vision is None:
            return None
        with vision.lock:
            dep = vision.data.get("d0")
            ts = float(vision.data.get("d0_ts", 0.0))
        if dep is None or dep.shape != (480, 640):
            return None
        cal = vision.cal3d
        Rm = np.array(cal["R"], dtype=float)
        tvec = np.array(cal["t"], dtype=float)
        fx, fy, cx, cy = cal["K"]
        H, W = dep.shape
        ys, xs = np.mgrid[0:H, 0:W]
        rr2 = (xs - float(u_c)) ** 2 + (ys - float(v_c)) ** 2
        ring = (rr2 >= r_in * r_in) & (rr2 <= r_out * r_out) & (dep > 200) & (dep < 1200)
        if int(np.count_nonzero(ring)) < 60:
            return None
        yy, xx = ys[ring], xs[ring]
        dd = dep[yy, xx].astype(np.float64)
        z_dep = dd * (Rm[2, 0] * (xx - cx) / fx + Rm[2, 1] * (yy - cy) / fy + Rm[2, 2]) + tvec[2]
        return float(np.median(z_dep)), z_dep, ts

    def _depth_check_lift(self, u, v, z_contact_plan, z_end_p2220, z_surf_deproj=-123.1):
        """Dark-room lift verification using ONLY IR depth (immune to room lights / blue object color).
        Ring r in [30,52] px around predicted lifted box-top center sits on lifted box top if held,
        whereas if box stayed on ground that ring sees ground-level box top (z_dep ~ -120) or bare floor (~ -211)."""
        cal = vision.cal3d
        Rm = np.array(cal["R"], dtype=float)
        tvec = np.array(cal["t"], dtype=float)
        fx, fy, cx, cy = cal["K"]
        da = Rm @ np.array([(float(u) - cx) / fx, (float(v) - cy) / fy, 1.0])
        lam = (float(z_surf_deproj) - float(tvec[2])) / float(da[2])
        pg = tvec + lam * da
        dz = float(z_end_p2220) - float(z_contact_plan)
        pl = pg + np.array([0.0, 0.0, dz])
        pc_l = Rm.T @ (pl - tvec)
        ul, vl = pc_l[0] / pc_l[2] * fx + cx, pc_l[1] / pc_l[2] * fy + cy
        z_expected = float(z_surf_deproj) + dz
        st = self._depth_ring_zstats(ul, vl, 30, 52)
        if st is None:
            return {"lifted": True, "reason": "depth_fallback_no_ring"}
        z_med, z_arr, _ = st
        frac = float(np.count_nonzero(np.abs(z_arr - z_expected) < 20.0)) / max(1, z_arr.size)
        lifted = (frac >= 0.30) and (z_med > (float(z_surf_deproj) + 0.45 * dz))
        print("%s DEPTH_LIFT_CHECK ring_z=%.1f expected=%.1f frac=%.2f lifted=%s" % (
            time.strftime("%H:%M:%S"), z_med, z_expected, frac, lifted), flush=True)
        return {"lifted": bool(lifted), "score_lift": round(frac, 3), "score_ground": round(z_med, 1),
                "up_disp": round(z_med, 1), "reason": "depth_ok"}

    def depth_boxes_plan(self):
        """Pure IR-depth box-top detection (works in total darkness). Never touches serial bus.
        Returns cluster centers mapped through pick_surface_plan for exact P2220 targets."""
        if vision is None:
            return {"mode": "depth_boxes", "ok": False, "error": "vision unavailable"}
        with vision.lock:
            dep = vision.data.get("d0")
            dts = float(vision.data.get("d0_ts", 0.0))
        if dep is None or dep.shape != (480, 640) or dts <= 0.0:
            return {"mode": "depth_boxes", "ok": False, "error": "no depth frame", "frame_age_s": None}
        age_pre = time.time() - dts
        if age_pre < -0.2 or age_pre > 1.5:
            return {"mode": "depth_boxes", "ok": False, "stale": True, "boxes": [],
                    "error": "stale depth frame (age=%.2fs > 1.5s)" % age_pre,
                    "frame_age_s": round(age_pre, 3), "ts": time.time(), "frame_ts": dts}
        import cv2 as _cv2
        cal = vision.cal3d
        Rm = np.array(cal["R"], dtype=float)
        tvec = np.array(cal["t"], dtype=float)
        fx, fy, cx, cy = cal["K"]
        H, W = dep.shape
        d_f = dep.astype(np.float32)
        # Precomputed fixed projection coefficient grids (calibration K, R are constant):
        # avoids rebuilding mgrid and divisions on every call (identical formula, lower latency)
        _ck = self.__dict__.get("_proj_coef")
        if _ck is None or _ck[0].shape != (H, W):
            vv, uu = np.mgrid[0:H, 0:W]
            uu32 = uu.astype(np.float32); vv32 = vv.astype(np.float32)
            A0 = (Rm[0, 0] * (uu32 - cx) / fx + Rm[0, 1] * (vv32 - cy) / fy + Rm[0, 2]).astype(np.float32)
            A1 = (Rm[1, 0] * (uu32 - cx) / fx + Rm[1, 1] * (vv32 - cy) / fy + Rm[1, 2]).astype(np.float32)
            A2 = (Rm[2, 0] * (uu32 - cx) / fx + Rm[2, 1] * (vv32 - cy) / fy + Rm[2, 2]).astype(np.float32)
            _ck = (A0, A1, A2)
            self._proj_coef = _ck
        A0, A1, A2 = _ck
        z_dep = d_f * A2 + float(tvec[2])
        x_dep = d_f * A0 + float(tvec[0])
        y_dep = d_f * A1 + float(tvec[1])
        valid_d = (dep > 300) & (dep < 1200)
        fa_p, fb_p, fc_p = self.FLOOR_PLANE_COEF
        hf_map = z_dep - (fa_p * x_dep + fb_p * y_dep + fc_p)
        band = (valid_d & (np.abs(z_dep - (-121.5)) < 11.0)).astype(np.uint8)
        band = _cv2.morphologyEx(band, _cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
        band = _cv2.morphologyEx(band, _cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
        n_lab, labels, stats, _ = _cv2.connectedComponentsWithStats(band, connectivity=8)
        boxes = []
        for i in range(1, n_lab):
            area = int(stats[i, _cv2.CC_STAT_AREA])
            bw = int(stats[i, _cv2.CC_STAT_WIDTH])
            bh = int(stats[i, _cv2.CC_STAT_HEIGHT])
            x0, y0 = int(stats[i, _cv2.CC_STAT_LEFT]), int(stats[i, _cv2.CC_STAT_TOP])
            if area < 1500 or bw < 45 or bh < 45:
                continue
            if bw > 165 or bh > 165:
                # Two or more touching equal-height boxes merge into one wide blob under 15x15 closing.
                # Subdivide the merged metric rectangle along its long axis instead of dropping the whole blob.
                try:
                    boxes.extend(self._split_merged_blob_boxes(
                        (labels == i), stats[i], valid_d, z_dep, x_dep, y_dep, hf_map,
                        Rm, tvec, fx, fy, cx, cy, W, H))
                except Exception as _e_sp:
                    print("SPLIT_MERGED_BOX_WARN: %s" % str(_e_sp)[:120], flush=True)
                continue
            ys, xs = np.nonzero(labels == i)
            # v1239: morphological closing fills interior depth holes (dep==0) with label=i, where deproj maps to
            # camera center tvec! NEVER compute medians over hole pixels; compute pure hole-free top-face mask via
            # height above fitted ground plane and fit metric minAreaRect in world (x_dep, y_dep) for true square center.
            fill = float(area) / max(1.0, float(bw * bh))
            complete = bool(fill > 0.62 and bw >= 78 and bh >= 78)
            ub_band, vb_band = round(x0 + bw * 0.5, 1), round(y0 + bh * 0.5, 1)
            in_frame_margin = bool(x0 > 2 and y0 > 2 and (x0 + bw) < (W - 2) and (y0 + bh) < (H - 2))
            ys, xs = np.nonzero(labels == i)
            vd_sel = valid_d[ys, xs]
            center_method = "legacy_uv_med"
            mu, mv = float(np.median(xs)), float(np.median(ys))
            mz = float(np.median(z_dep[ys, xs]))
            mx_d, my_d = float(np.median(x_dep[ys, xs])), float(np.median(y_dep[ys, xs]))
            rect_w = rect_h = 0.0
            rect_cx_m = rect_cy_m = None
            rect_pts_m = None
            if int(np.sum(vd_sel)) >= 800:
                ys_v, xs_v = ys[vd_sel], xs[vd_sel]
                hf_v = hf_map[ys_v, xs_v]
                h50 = float(np.median(hf_v))
                top_raw = (np.abs(hf_map - h50) <= 10.5).astype(np.uint8)
                tm = np.zeros_like(top_raw)
                sy0, sy1 = max(0, y0 - 6), min(H, y0 + bh + 6)
                sx0, sx1 = max(0, x0 - 6), min(W, x0 + bw + 6)
                tm[sy0:sy1, sx0:sx1] = top_raw[sy0:sy1, sx0:sx1]
                tm = _cv2.morphologyEx(tm, _cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
                nl2, l2, st2, _ = _cv2.connectedComponentsWithStats(tm, connectivity=8)
                if nl2 > 1:
                    kb = 1 + int(np.argmax(st2[1:, _cv2.CC_STAT_AREA]))
                    valid_top = (l2 == kb) & valid_d & (np.abs(hf_map - h50) <= 10.5)
                    tys, txs = np.nonzero(valid_top)
                    if len(txs) >= 1500:
                        mz = float(np.median(z_dep[tys, txs]))
                        mx_d, my_d = float(np.median(x_dep[tys, txs])), float(np.median(y_dep[tys, txs]))
                        pts_xy = np.column_stack([x_dep[tys, txs], y_dep[tys, txs]]).astype(np.float32)
                        try:
                            (rx, ry), (rw, rh), _ang = _cv2.minAreaRect(pts_xy)
                            rect_cx_m, rect_cy_m = float(rx), float(ry)
                            # Expand 4mm/side (+2% scale) to compensate top-point-cloud edge erosion for full outer-edge framing
                            box4 = _cv2.boxPoints(((float(rx), float(ry)), (float(rw), float(rh)), float(_ang)))
                            ctr4 = box4.mean(axis=0)
                            rect_pts_m = ctr4 + (box4 - ctr4) * 1.04
                        except Exception:
                            rx = ry = None
                        if rx is not None:
                            rect_w, rect_h = min(float(rw), float(rh)), max(float(rw), float(rh))
                        if rx is not None and 50.0 <= rect_w <= rect_h <= 200.0 and (rect_w / max(1.0, rect_h)) >= 0.78:
                            gx, gy = float(rx), float(ry)
                            pc = Rm.T @ (np.array([gx, gy, mz]) - tvec)
                            if abs(float(pc[2])) > 1.0:
                                uc_p, vc_p = float(pc[0] / pc[2] * fx + cx), float(pc[1] / pc[2] * fy + cy)
                                if 0.0 <= uc_p < W and 0.0 <= vc_p < H:
                                    mu, mv = uc_p, vc_p
                                    mx_d, my_d = gx, gy
                                    center_method = "min_rect_top"
                        if center_method != "min_rect_top":
                            # Fallback: mean of hole-free top-face 3D points projected back to pixel (still much better than legacy median)
                            gx, gy = float(np.mean(x_dep[tys, txs])), float(np.mean(y_dep[tys, txs]))
                            pc = Rm.T @ (np.array([gx, gy, mz]) - tvec)
                            if abs(float(pc[2])) > 1.0:
                                uc_p, vc_p = float(pc[0] / pc[2] * fx + cx), float(pc[1] / pc[2] * fy + cy)
                                if 0.0 <= uc_p < W and 0.0 <= vc_p < H:
                                    mu, mv = uc_p, vc_p
                                    mx_d, my_d = gx, gy
                                    center_method = "top_3d_mean"
            if center_method == "min_rect_top":
                # Rotation-invariant physical completeness: metric square side lengths ~100mm, not axis-aligned bbox fill
                complete = bool(68.0 <= rect_w <= 124.0 and rect_h <= 124.0 and (rect_w / max(1.0, rect_h)) >= 0.72)
            try:
                xp, yp, zg, zh, _dm, _zc = self.pick_surface_plan(mu, mv, z_plane=mz)
            except Exception:
                continue
            S = math.hypot(xp, yp)
            # Match start_pick preflight EXACTLY: cruise z=30.0, hover z=zh, press z=zg (not hardcoded 45.0)
            ok_cruise = self.ik_planar_ok(xp, yp, 30.0)[0]
            ok_hi = self.ik_planar_ok(xp, yp, zh)[0]
            ok_pr = self.ik_planar_ok(xp, yp, zg)[0]
            # ub, vb now also point to refined true center so callers using ub/vb get centered picks too;
            # raw band bbox center preserved in band_ub, band_vb.
            ub, vb = round(mu, 1), round(mv, 1)
            # Project metric top-face rectangle 4 corners to image pixels for exact outer-edge polygon framing
            quad_px = None
            if rect_pts_m is not None:
                try:
                    qlist = []
                    for qx, qy in rect_pts_m:
                        pcq = Rm.T @ (np.array([float(qx), float(qy), mz]) - tvec)
                        if abs(float(pcq[2])) > 1.0:
                            qu = float(pcq[0] / pcq[2] * fx + cx)
                            qv = float(pcq[1] / pcq[2] * fy + cy)
                            qlist.append((qu, qv))
                    if len(qlist) == 4:
                        qlist.sort(key=lambda p: math.atan2(p[1] - mv, p[0] - mu))
                        quad_px = [[round(p[0], 1), round(p[1], 1)] for p in qlist]
                except Exception:
                    quad_px = None
            if quad_px is None:
                hw_q, hh_q = max(20.0, bw * 0.5), max(20.0, bh * 0.5)
                quad_px = [[round(mu - hw_q, 1), round(mv - hh_q, 1)], [round(mu + hw_q, 1), round(mv - hh_q, 1)],
                           [round(mu + hw_q, 1), round(mv + hh_q, 1)], [round(mu - hw_q, 1), round(mv + hh_q, 1)]]
            qxs = [p[0] for p in quad_px]
            qvs = [p[1] for p in quad_px]
            boxes.append({"u": ub, "v": vb, "ub": ub, "vb": vb,
                          "band_u": round(float(np.median(xs)), 1), "band_v": round(float(np.median(ys)), 1),
                          "band_ub": ub_band, "band_vb": vb_band,
                          "quad_px": quad_px,
                          "qx1": round(min(qxs), 1), "qy1": round(min(qvs), 1),
                          "qx2": round(max(qxs), 1), "qy2": round(max(qvs), 1),
                          "center_method": center_method, "rect_w_mm": round(rect_w, 1), "rect_h_mm": round(rect_h, 1),
                          "X": round(xp, 1), "Y": round(yp, 1), "x_dep": round(mx_d, 1), "y_dep": round(my_d, 1),
                          "S": round(S, 1), "z_dep": round(mz, 1), "area": area, "w": bw, "h": bh,
                          "complete": complete, "reachable": bool(ok_cruise and ok_hi and ok_pr),
                          "z_goal": round(zg, 1), "z_hover": round(zh, 1)})
        # Sort: reachable & complete first, then comfort S~270
        boxes.sort(key=lambda b: (0 if (b["reachable"] and b["complete"]) else (1 if b["reachable"] else 2), abs(b["S"] - 275.0)))
        return {"mode": "depth_boxes", "ok": True, "ts": time.time(), "frame_ts": dts,
                "frame_age_s": round(time.time() - dts, 3), "stale": False,
                "floor_z_dep": -220.3, "floor_plane": list(self.FLOOR_PLANE_COEF), "boxes": boxes}

    def _db_compute_worker(self):
        """Dedicated background thread (NOT asyncio.to_thread pool): compute depth boxes on fresh depth
        frames at native camera rate (up to ~14Hz), atomically update cache and sequence number.
        Pure depth read, never touches serial bus, runs during pick/place tasks too."""
        import cv2 as _cv2
        try:
            _cv2.setNumThreads(1)   # avoid OpenCV internal thread contention jitter on small 640x480 grids
        except Exception:
            pass
        last_dts = 0.0
        last_run = 0.0
        while True:
            try:
                if vision is None:
                    time.sleep(0.1)
                    continue
                with vision.lock:
                    dts = float(vision.data.get("d0_ts", 0.0))
                now_t = time.time()
                if dts <= 0.0 or dts <= last_dts or (now_t - last_run) < 0.06:
                    time.sleep(0.012)
                    continue
                res = self.depth_boxes_plan()
                last_dts = dts
                last_run = time.time()
                self._db_cache = res
                self._db_cache_wall = last_run
                self._db_seq = int(getattr(self, "_db_seq", 0)) + 1
            except Exception as e:
                print("DB_WORKER_ERR: %s" % str(e)[:140], flush=True)
                time.sleep(0.2)

    def _split_merged_blob_boxes(self, mask_i, st_i, valid_d, z_dep, x_dep, y_dep, hf_map, Rm, tvec, fx, fy, cx, cy, W, H):
        """Split touching equal-height box tops (one merged wide metric rectangle) into N equal sub-boxes.
        Pure geometry on already-captured depth arrays; never touches serial bus or task state."""
        import cv2 as _cv2
        ys, xs = np.nonzero(mask_i)
        vd = valid_d[ys, xs]
        if int(np.sum(vd)) < 800:
            return []
        ys_v, xs_v = ys[vd], xs[vd]
        h50 = float(np.median(hf_map[ys_v, xs_v]))
        x0b, y0b, bw_b, bh_b = int(st_i[0]), int(st_i[1]), int(st_i[2]), int(st_i[3])
        top_all = (valid_d & (np.abs(hf_map - h50) <= 10.5)).astype(np.uint8)
        tm = np.zeros_like(top_all)
        y0, y1 = max(0, y0b - 6), min(H, y0b + bh_b + 6)
        x0, x1 = max(0, x0b - 6), min(W, x0b + bw_b + 6)
        dil_blob = _cv2.dilate(mask_i.astype(np.uint8), np.ones((7, 7), np.uint8))
        tm[y0:y1, x0:x1] = (top_all * dil_blob)[y0:y1, x0:x1]
        tm = _cv2.morphologyEx(tm, _cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        nl2, l2, st2, _ = _cv2.connectedComponentsWithStats(tm, connectivity=8)
        if nl2 <= 1:
            return []
        kb = 1 + int(np.argmax(st2[1:, _cv2.CC_STAT_AREA]))
        tys, txs = np.nonzero((l2 == kb) & valid_d & (np.abs(hf_map - h50) <= 10.5))
        if len(txs) < 1500:
            return []
        mz_all = float(np.median(z_dep[tys, txs]))
        pts_xy = np.column_stack([x_dep[tys, txs], y_dep[tys, txs]]).astype(np.float32)
        (rx, ry), (rw, rh), ang = _cv2.minAreaRect(pts_xy)
        box4 = _cv2.boxPoints(((float(rx), float(ry)), (float(rw), float(rh)), float(ang))).astype(np.float64)
        e01 = box4[1] - box4[0]
        e12 = box4[2] - box4[1]
        len01 = float(np.hypot(e01[0], e01[1]))
        len12 = float(np.hypot(e12[0], e12[1]))
        if len01 >= len12:
            long_u = e01 / max(len01, 1e-6); L_len = len01
            short_u = e12 / max(len12, 1e-6); W_len = len12
        else:
            long_u = e12 / max(len12, 1e-6); L_len = len12
            short_u = e01 / max(len01, 1e-6); W_len = len01
        C = np.array([float(rx), float(ry)])
        if L_len < 1e-3 or W_len < 1e-3:
            return []

        n_split = 1
        ratio = L_len / max(1.0, W_len)
        if ratio >= 1.55:
            n_split = max(2, min(4, int(round(L_len / max(70.0, W_len)))))
        if not (50.0 <= (L_len / n_split) <= 145.0 and 50.0 <= W_len <= 145.0):
            return []
        # If split returns to a single oversized slab (>132mm long edge), reject rather than mislabel as one box
        if n_split == 1 and L_len > 132.0:
            return []

        out = []
        for k in range(n_split):
            offset_t = -L_len / 2.0 + (k + 0.5) * (L_len / n_split)
            c_sub = C + long_u * offset_t
            half_l = (L_len / n_split) / 2.0 * 1.03
            half_w = W_len / 2.0 * 1.03
            corners_w = [
                c_sub - long_u * half_l - short_u * half_w,
                c_sub + long_u * half_l - short_u * half_w,
                c_sub + long_u * half_l + short_u * half_w,
                c_sub - long_u * half_l + short_u * half_w,
            ]
            gx, gy = float(c_sub[0]), float(c_sub[1])
            near = (np.abs(x_dep - gx) < 22) & (np.abs(y_dep - gy) < 22) & valid_d & (np.abs(hf_map - h50) <= 12.0)
            mz_k = float(np.median(z_dep[near])) if int(np.sum(near)) >= 100 else mz_all
            qlist = []
            for pw in corners_w:
                pcq = Rm.T @ (np.array([float(pw[0]), float(pw[1]), mz_k]) - tvec)
                if abs(float(pcq[2])) <= 1.0:
                    qlist = []
                    break
                qlist.append((float(pcq[0] / pcq[2] * fx + cx), float(pcq[1] / pcq[2] * fy + cy)))
            if len(qlist) != 4:
                continue
            mc_u = sum(p[0] for p in qlist) / 4.0
            mc_v = sum(p[1] for p in qlist) / 4.0
            qlist.sort(key=lambda p: math.atan2(p[1] - mc_v, p[0] - mc_u))
            quad_px = [[round(p[0], 1), round(p[1], 1)] for p in qlist]
            pc_k = Rm.T @ (np.array([gx, gy, mz_k]) - tvec)
            if abs(float(pc_k[2])) <= 1.0:
                continue
            mu = float(pc_k[0] / pc_k[2] * fx + cx)
            mv = float(pc_k[1] / pc_k[2] * fy + cy)
            if not (0.0 <= mu < W and 0.0 <= mv < H):
                continue
            try:
                xp, yp, zg, zh, _dm, _zc = self.pick_surface_plan(mu, mv, z_plane=mz_k)
            except Exception:
                continue
            S = math.hypot(xp, yp)
            ok_cruise = self.ik_planar_ok(xp, yp, 30.0)[0]
            ok_hi = self.ik_planar_ok(xp, yp, zh)[0]
            ok_pr = self.ik_planar_ok(xp, yp, zg)[0]
            sw_l, sw_w = L_len / n_split, W_len
            complete = bool(62.0 <= sw_w and sw_l <= 135.0 and (min(sw_l, sw_w) / max(1.0, max(sw_l, sw_w))) >= 0.72)
            qxs = [p[0] for p in quad_px]
            qvs = [p[1] for p in quad_px]
            out.append({"u": round(mu, 1), "v": round(mv, 1), "ub": round(mu, 1), "vb": round(mv, 1),
                        "band_u": round(float(np.median(xs)), 1), "band_v": round(float(np.median(ys)), 1),
                        "band_ub": round(x0b + bw_b * 0.5, 1), "band_vb": round(y0b + bh_b * 0.5, 1),
                        "quad_px": quad_px,
                        "qx1": round(min(qxs), 1), "qy1": round(min(qvs), 1),
                        "qx2": round(max(qxs), 1), "qy2": round(max(qvs), 1),
                        "center_method": "split_rect_top", "rect_w_mm": round(min(sw_l, sw_w), 1),
                        "rect_h_mm": round(max(sw_l, sw_w), 1),
                        "X": round(xp, 1), "Y": round(yp, 1), "x_dep": round(gx, 1), "y_dep": round(gy, 1),
                        "S": round(S, 1), "z_dep": round(mz_k, 1), "area": int(len(xs)) // n_split,
                        "w": int(round(bw_b / n_split)), "h": bh_b,
                        "complete": complete, "reachable": bool(ok_cruise and ok_hi and ok_pr),
                        "z_goal": round(zg, 1), "z_hover": round(zh, 1)})
        return out

    def _vision_check_lift(self, i_before, u, v, z_contact_plan, z_end_p2220, z_surf_deproj=-123.1):
        """Verify with main overhead camera whether box pattern moved from ground to lifted position.
        Physics: lifting ~82mm closer to camera shifts box top outward/upward along ray and magnifies size (~1.12x).
        Lifted iff (a) ground footprint pattern vanished (NCC low) AND (b) pattern matched near predicted lifted pixel
        AND (c) matched location shifted upward by >=45% of predicted vertical image shift."""
        res = {"lifted": True, "reason": "fallback"}
        if i_before is None or float(i_before.mean()) < 15.0:
            print("%s LIFT_CHECK_SWITCH_TO_DEPTH (dark RGB mean=%s)" % (time.strftime("%H:%M:%S"), ("%.1f" % float(i_before.mean())) if i_before is not None else "None"), flush=True)
            return self._depth_check_lift(u, v, z_contact_plan, z_end_p2220, z_surf_deproj=z_surf_deproj)
        i_after, _ = self._get_main_bgr(after_ts=0.0, timeout=0.3)
        if i_after is None or i_after.shape != i_before.shape:
            res["reason"] = "no_after_frame"
            return res
        cal = vision.cal3d
        Rm = np.array(cal["R"], dtype=float)
        tvec = np.array(cal["t"], dtype=float)
        fx, fy, cx, cy = cal["K"]
        da = Rm @ np.array([(float(u) - cx) / fx, (float(v) - cy) / fy, 1.0])
        lam = (float(z_surf_deproj) - float(tvec[2])) / float(da[2])
        pg = tvec + lam * da
        dz = float(z_end_p2220) - float(z_contact_plan)
        pl = pg + np.array([0.0, 0.0, dz])
        pc_l = Rm.T @ (pl - tvec)
        pc_g = Rm.T @ (pg - tvec)
        ul, vl = pc_l[0] / pc_l[2] * fx + cx, pc_l[1] / pc_l[2] * fy + cy
        scale = float(pc_g[2]) / max(1.0, float(pc_l[2]))

        H, W = i_before.shape[:2]
        Rp = 32
        offs = np.arange(-Rp, Rp + 1)
        UU, VV = np.meshgrid(offs, offs)
        mask = (UU * UU + VV * VV) >= (22 * 22)
        us = np.clip(np.round(float(u) + UU / scale).astype(int), 0, W - 1)
        vs = np.clip(np.round(float(v) + VV / scale).astype(int), 0, H - 1)
        tmpl_l = i_before[vs, us].astype(np.float64)

        def ncc_at(arr, uc, vc, tmpl):
            uu = np.clip(uc + UU, 0, W - 1)
            vv = np.clip(vc + VV, 0, H - 1)
            cand = arr[vv, uu].astype(np.float64)
            tf = tmpl[mask].reshape(-1)
            cf = cand[mask].reshape(-1)
            t0v = tf - tf.mean()
            c0v = cf - cf.mean()
            dn = math.sqrt(float(np.dot(t0v, t0v)) * float(np.dot(c0v, c0v))) + 1e-9
            return float(np.dot(t0v, c0v)) / dn

        best_s, best_xy = -1.0, (int(round(ul)), int(round(vl)))
        for dy in range(-28, 29, 2):
            for dx in range(-28, 29, 2):
                uc, vc = int(round(ul)) + dx, int(round(vl)) + dy
                s = ncc_at(i_after, uc, vc, tmpl_l)
                if s > best_s:
                    best_s, best_xy = s, (uc, vc)

        tmpl_g = i_before[np.clip(np.round(float(v) + VV).astype(int), 0, H - 1),
                          np.clip(np.round(float(u) + UU).astype(int), 0, W - 1)].astype(np.float64)
        best_sg, best_gxy = -1.0, (int(round(u)), int(round(v)))
        for dy in range(-14, 15, 2):
            for dx in range(-14, 15, 2):
                uc, vc = int(round(u)) + dx, int(round(v)) + dy
                s = ncc_at(i_after, uc, vc, tmpl_g)
                if s > best_sg:
                    best_sg, best_gxy = s, (uc, vc)

        up_disp = (float(v) - float(best_xy[1])) / max(1.0, (float(v) - float(vl)))
        lifted = (best_sg < 0.55) and (best_s >= 0.35) and (up_disp >= 0.45)
        reason_tag = "ok"
        # v1239: hybrid RGB+depth cross-check to prevent FALSE-NEGATIVE lift check venting pump in mid-air!
        # When RGB ground pattern partially vanished (s_ground < 0.48) yet RGB lifted NCC is borderline (<0.35),
        # pump OFF would drop a possibly-held box from Z~40mm (box bounces & shifts -> next retry grasps off-center!).
        # Ask IR depth independently; only trust RGB negative if depth ALSO says not lifted.
        if (not lifted) and best_sg < 0.48:
            dchk = self._depth_check_lift(u, v, z_contact_plan, z_end_p2220, z_surf_deproj=z_surf_deproj)
            if dchk.get("lifted"):
                lifted = True
                reason_tag = "rgb_depth_hybrid_ok"
                print("%s LIFT_CHECK_HYBRID_OVERRIDE rgb_sg=%.3f rgb_sl=%.3f depth_frac=%.3f -> KEEP HOLDING (no mid-air drop)" % (
                    time.strftime("%H:%M:%S"), best_sg, best_s, float(dchk.get("score_lift", 0.0))), flush=True)
        print("%s PICK_VISION_CHECK u=%.1f v=%.1f s_ground=%.3f s_lift=%.3f up=%.2f lifted=%s" % (
            time.strftime("%H:%M:%S"), u, v, best_sg, best_s, up_disp, lifted), flush=True)
        return {"lifted": bool(lifted), "score_ground": round(best_sg, 3),
                "score_lift": round(best_s, 3), "up_disp": round(up_disp, 2), "reason": reason_tag}

    def _run_pick(self, u, v):
        Xt, Yt, z_goal, Z_HOVER, d_top, z_surf_arm = self.pick_surface_plan(u, v)
        self._run_pick_core(Xt, Yt, u, v, z_goal, z_hover=Z_HOVER, z_surf_deproj=-123.1)

    def _safe_obs_for_point(self, Xt, Yt):
        """Return an unoccluding safe observation pose (ox,oy,oz) so overhead camera sees target clearly."""
        ox, oy, oz = self.OBS_STANDBY
        cands = [(ox, oy, oz), (175.0, 80.0, 36.0), (120.0, -160.0, 36.0), (250.0, -60.0, 36.0), (110.0, 140.0, 38.0)]
        for x, y, z in cands:
            if math.hypot(x - Xt, y - Yt) >= 82.0 and self.ik_planar_ok(x, y, z)[0]:
                return (x, y, z)
        for x, y, z in cands:
            if self.ik_planar_ok(x, y, z)[0]:
                return (x, y, z)
        return (ox, oy, oz)

    def _read_odom_fresh(self, max_age=0.6):
        if vision is None:
            return None
        with vision.lock:
            od = vision.data.get("odom")
        if not od or len(od) < 6:
            return None
        if time.time() - float(od[5]) > max_age:
            return None
        return od

    def _odom_disp_over(self, window_s=0.25):
        now_t = time.time()
        od = self._read_odom_fresh(0.6)
        if od is None:
            return None, None
        hist = getattr(self, "_odom_hist", None)
        if hist is None:
            hist = []
            self._odom_hist = hist
        hist.append((now_t, float(od[3]), float(od[4])))
        while hist and now_t - hist[0][0] > max(0.8, window_s * 2.5):
            hist.pop(0)
        v_mag = math.hypot(float(od[0]), float(od[1]))
        w_mag = abs(float(od[2]))
        pts = [(t, x, y) for (t, x, y) in hist if now_t - t <= window_s + 0.03]
        if len(pts) < 2 or (pts[-1][0] - pts[0][0]) < window_s * 0.7:
            return (v_mag, w_mag), None
        xs = [p[1] for p in pts]
        ys = [p[2] for p in pts]
        span = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
        return (v_mag, w_mag), span

    def _chassis_stopped_now(self):
        """True iff base has fresh /odom, speed<=0.02m/s, |wz|<=0.05rad/s and <=3mm displacement over ~0.24s."""
        vw, _ = self._odom_disp_over(0.25)
        if vw is None or vw[0] > 0.02 or vw[1] > 0.05:
            return False
        t0 = time.time()
        x0, y0 = None, None
        od = self._read_odom_fresh(0.6)
        if od is None:
            return False
        x0, y0 = float(od[3]), float(od[4])
        t_end = time.time() + 0.24
        while time.time() < t_end:
            time.sleep(0.04)
        od2 = self._read_odom_fresh(0.6)
        if od2 is None:
            return False
        vw2 = (math.hypot(float(od2[0]), float(od2[1])), abs(float(od2[2])))
        disp = math.hypot(float(od2[3]) - x0, float(od2[4]) - y0)
        span_ok = (time.time() - t0) >= 0.20
        return bool(vw2[0] <= 0.02 and vw2[1] <= 0.05 and disp <= 0.003 and span_ok)

    def _wait_chassis_settled(self, timeout_s=2.5):
        t_end = time.time() + float(timeout_s)
        stable_since = None
        while time.time() < t_end:
            self._t_check_abort()
            od = self._read_odom_fresh(0.6)
            if od is None:
                time.sleep(0.06)
                continue
            vw, span = self._odom_disp_over(0.25)
            if vw is not None and vw[0] <= 0.02 and vw[1] <= 0.05:
                if span is not None and span <= 0.003:
                    if stable_since is None:
                        stable_since = time.time()
                    elif time.time() - stable_since >= 0.08:
                        return True
                else:
                    # span still filling up its 0.25s window: require stationary confirmation via short settle
                    if stable_since is None:
                        stable_since = time.time()
                    elif time.time() - stable_since >= 0.26:
                        vw2, span2 = self._odom_disp_over(0.25)
                        if vw2 is not None and vw2[0] <= 0.02 and vw2[1] <= 0.05 and (span2 is None or span2 <= 0.003):
                            return True
            else:
                stable_since = None
            time.sleep(0.05)
        return False

    def _relocate_pick_target(self, u_ref, v_ref, radius_px=80.0):
        """Find nearest currently-detected reachable box near (u_ref, v_ref) on fresh depth, return new pick plan or None."""
        if vision is None:
            return None
        t_wait0 = time.time()
        while time.time() - t_wait0 < 0.8:
            with vision.lock:
                dts = float(vision.data.get("d0_ts", 0.0))
            if dts > 0 and (time.time() - dts) <= 0.9:
                break
            time.sleep(0.05)
        try:
            db = self.depth_boxes_plan()
        except Exception:
            return None
        if not db or not db.get("ok"):
            return None
        cand_pools = [
            [b for b in (db.get("boxes") or []) if b.get("reachable") and b.get("complete")],
            [b for b in (db.get("boxes") or []) if b.get("reachable")],
        ]
        for pool in cand_pools:
            best = None
            best_d = 1e9
            for b in pool:
                d = math.hypot(float(b["u"]) - float(u_ref), float(b["v"]) - float(v_ref))
                if d <= float(radius_px) and d < best_d:
                    best = b
                    best_d = d
            if best is not None:
                u2, v2 = float(best["u"]), float(best["v"])
                zp = float(best["z_dep"])
                try:
                    xp, yp, zg, zh, _dm, _zc = self.pick_surface_plan(u2, v2, z_plane=zp)
                except Exception:
                    return None
                ok1 = self.ik_planar_ok(xp, yp, 30.0)[0]
                ok2 = self.ik_planar_ok(xp, yp, zh)[0]
                ok3 = self.ik_planar_ok(xp, yp, zg)[0]
                if ok1 and ok2 and ok3:
                    print("%s RELOCATE_PICK ok from (%.1f,%.1f) -> (%.1f,%.1f) shift=%.1fpx S=%.1f zg=%.1f" % (
                        time.strftime("%H:%M:%S"), u_ref, v_ref, u2, v2, best_d, math.hypot(xp, yp), zg), flush=True)
                    return (u2, v2, float(xp), float(yp), float(zg), float(zh), zp)
        return None

    def _ensure_chassis_still_for_pick(self, Xt, Yt, u, v, z_surf_deproj, z_goal):
        """Before descending on a pick: if base is moving, retreat to safe obs, brake-wait until physically still,
        then re-locate box center on fresh depth. If already still, pass through with zero extra motion/delay."""
        if self._chassis_stopped_now():
            return (False, Xt, Yt, z_goal, None, u, v, z_surf_deproj)
        cruise_feed = int(self._get_tune()["cruise_feed"])
        ox, oy, oz = self._safe_obs_for_point(Xt, Yt)
        self._set_task(step="approach", msg="车未停稳：臂退到安全观察位，正在刹停底盘准备重新定位物块…")
        try:
            cx0, cy0, cz0 = self._t_pxyz()
            moves = []
            if cz0 < 26.0:
                moves.append((cx0, cy0, 30.0, 3200))
            moves.append((ox, oy, oz, cruise_feed))
            self._g0_batch(moves, timeout=12.0, tag="pick_obs_for_still")
        except Exception:
            self._g0_batch([(ox, oy, oz, cruise_feed)], timeout=12.0, tag="pick_obs_for_still_simple")
        self._set_task(step="approach", msg="等待底盘物理停稳（速度归零且无滑移）…")
        if not self._wait_chassis_settled(2.5):
            raise RuntimeError("底盘在 2.5 秒内未停稳，已在安全高度取消抓取（未下压），请停车后再点绿框")
        # Allow fresh depth frame captured after base stopped
        t_st0 = time.time()
        if vision is not None:
            while time.time() - t_st0 < 0.6:
                with vision.lock:
                    dts = float(vision.data.get("d0_ts", 0.0))
                if dts >= t_st0 - 0.1 and (time.time() - dts) < 0.5:
                    break
                time.sleep(0.05)
        loc = self._relocate_pick_target(u, v, radius_px=80.0)
        if loc is None:
            raise RuntimeError("车停稳后在原目标附近未找到可达物块（车滑移或物块移动），已在安全位取消抓取（未下压），请重新点绿框")
        u2, v2, xt2, yt2, zg2, zh2, zp2 = loc
        self._set_task(step="approach", msg="底盘已停稳，已对准物块最新中心，开始抓取…")
        return (True, xt2, yt2, zg2, zh2, u2, v2, zp2)

    def _two_stage_lift_moves(self, x, y, z_from, z_to, feed_fast, peel_mm, feed_peel):
        """1 or 2 vertical lift waypoints executed in ONE _g0_batch (one M400 barrier, no intermediate stop).
        Stage 1 peels gently for peel_mm so vacuum seal is not yanked off; stage 2 climbs fast past tiny-segment ceiling."""
        z_from, z_to = float(z_from), float(z_to)
        feed_fast, feed_peel, peel_mm = float(feed_fast), float(feed_peel), float(peel_mm)
        if peel_mm >= 4.0 and (z_to - z_from) > (peel_mm + 12.0):
            z_mid = z_from + peel_mm
            if self.ik_planar_ok(x, y, z_mid)[0] and self.ik_planar_ok(x, y, z_to)[0]:
                return [(x, y, z_mid, feed_peel), (x, y, z_to, feed_fast)]
        return [(x, y, z_to, feed_fast)]

    def _run_pick_core(self, Xt, Yt, u, v, z_goal, z_hover=None, z_surf_deproj=-123.1):
        if getattr(self, "dry_run", False):
            return self._run_dry_sim("pick")
        t_pick0 = time.time()
        _seg_times = []

        def _mark(name):
            now_t = time.time()
            _seg_times.append("%s:%.2f" % (name, now_t - _prev[0]))
            _prev[0] = now_t

        _prev = [t_pick0]
        tn = self._get_tune()
        cruise_feed = int(tn["cruise_feed"])
        lift_feed = int(tn["lift_feed"])
        press_feed = int(tn["press_feed"])
        press_hold_s = float(tn["press_hold_s"])
        direct_press = int(tn["direct_press"])
        Z_HOVER = float(z_hover) if z_hover is not None else min(-10.0, float(z_goal) + 12.0 + float(tn.get("z_hover_off", 22.0)))
        Z_CRUISE, Z_CARRY = 28.0, 40.0
        z_contact_plan = float(z_goal) + 12.0
        Z_SURF = round(z_goal + 12.0 + 12.0, 1)
        u_init, v_init = float(u), float(v)   # anchor search around user's ORIGINAL click to avoid drift-chaining
        print("%s FAST_PICK_PLAN u=%.1f v=%.1f -> Xt=%.2f Yt=%.2f z_hover=%.2f z_goal=%.2f" % (time.strftime("%H:%M:%S"), u, v, Xt, Yt, Z_HOVER, z_goal), flush=True)
        ok1, w1 = self.ik_planar_ok(Xt, Yt, Z_CRUISE)
        if not ok1:
            raise RuntimeError("点击位置超出高空可达范围（%s，X=%.0f Y=%.0f）" % (w1, Xt, Yt))

        # Moving-base gate: only runs if base is currently moving; re-locates target on fresh depth once stopped
        _ch_chg, Xt, Yt, z_goal, zh_gate, u, v, zs_gate = self._ensure_chassis_still_for_pick(Xt, Yt, u, v, z_surf_deproj, z_goal)
        if _ch_chg:
            if zh_gate is not None:
                Z_HOVER = float(zh_gate)
            z_surf_deproj = float(zs_gate)
            z_contact_plan = float(z_goal) + 12.0
            Z_SURF = round(z_goal + 12.0 + 12.0, 1)
            self._set_task(pick_px=[round(u, 1), round(v, 1)], z_surf_deproj=round(z_surf_deproj, 2))

        i_before, _ = self._get_main_bgr(after_ts=0.0, timeout=0.2)

        cx, cy, cz = self._t_pxyz()
        self._update_tel_xyz_cache(cx, cy, cz)
        self._set_task(step="approach", msg="快速移动并预抽真空中…")
        if cz < 23.0:
            self._g0_batch([(cx, cy, 28.0, 2800)], timeout=9.0, tag="pick_precruise")
        self._pump_direct(True)

        first_press_done = False
        z_contact = float(z_goal)
        if direct_press == 3:
            # Mode 3: ONE 3D diagonal from current pose straight to low hover (z_contact + z_hover_off) -> short press.
            # Safety geometry: nozzle bottom Z_world goes monotonically from start height down to low hover (~108mm) > box top (95mm).
            z_h_low = min(-14.0, z_contact_plan + float(tn.get("z_hover_off", 11.0)))
            z_h_low = max(z_goal + 11.0, z_h_low)
            self._set_task(step="probe", msg="三维斜线直达预压并柔和压紧…")
            self._g0_batch([(Xt, Yt, z_h_low, cruise_feed), (Xt, Yt, z_goal, press_feed)],
                           timeout=18.0, tag="diag_to_hover_then_press")
            _mark("diag_press")
            first_press_done = True
            try:
                _, _, cz_chk = self._t_pxyz()
                z_contact = float(cz_chk)
            except Exception:
                pass
            self._set_task(z_contact=round(z_contact, 2), z_surf=Z_SURF, z_contact_plan=round(z_contact_plan, 2))
        elif direct_press == 2:
            # Mode 2: fast air to low hover, then gentle short press (air segment runs at high F)
            z_h_low = min(-14.0, z_contact_plan + float(tn.get("z_hover_off", 12.0)))
            z_h_low = max(z_goal + 12.0, z_h_low)
            self._set_task(step="probe", msg="快速下空段并柔和压紧密封…")
            self._g0_batch([(Xt, Yt, Z_CRUISE, cruise_feed), (Xt, Yt, z_h_low, max(cruise_feed, 3200))],
                           timeout=11.0, tag="air_to_low_hover")
            _mark("air_hover")
            self._g0_batch([(Xt, Yt, z_goal, press_feed)], timeout=10.0, tag="short_press")
            _mark("press")
            first_press_done = True
            try:
                _, _, cz_chk = self._t_pxyz()
                z_contact = float(cz_chk)
            except Exception:
                pass
            self._set_task(z_contact=round(z_contact, 2), z_surf=Z_SURF, z_contact_plan=round(z_contact_plan, 2))
        elif direct_press == 1:
            # ONE smooth cruise + ONE direct vertical press (planner auto-decelerates to 0 at z_goal)
            self._set_task(step="probe", msg="高空快移并一次柔和压紧密封…")
            self._g0_batch([(Xt, Yt, Z_CRUISE, cruise_feed), (Xt, Yt, z_goal, press_feed)],
                           timeout=15.0, tag="cruise_press_direct")
            z_contact = z_goal
            first_press_done = True
            try:
                _, _, cz_chk = self._t_pxyz()
                z_contact = float(cz_chk)
            except Exception:
                pass
            self._set_task(z_contact=round(z_contact, 2), z_surf=Z_SURF, z_contact_plan=round(z_contact_plan, 2))
        else:
            self._g0_batch([(Xt, Yt, Z_CRUISE, cruise_feed), (Xt, Yt, Z_HOVER, 2500)],
                           timeout=15.0, tag="cruise_hover")

        max_attempts = int(tn.get("pick_max_retries", self.PICK_MAX_RETRIES)) + 1
        check = {"lifted": True, "reason": "init"}
        z_final = Z_CARRY
        success = False
        giveup_reason = None

        for attempt in range(max_attempts):
            self._t_check_abort()
            if attempt > 0:
                # Never repeat at fixed old coordinates: vent pump, lift clear to unoccluding obs, re-locate live box top
                self._pump_direct(False)
                with self.task_lock:
                    self.task_holding = False
                self._set_task(step="re_pick", msg="首次未吸起：关泵退回安全位并重新寻找物块最新中心（不定点重复）…")
                cx_r, cy_r, cz_r = self._t_pxyz()
                ox_r, oy_r, oz_r = self._safe_obs_for_point(Xt, Yt)
                moves_r = []
                if cz_r < 42.0:
                    moves_r.append((cx_r, cy_r, 44.0, lift_feed))
                moves_r.append((ox_r, oy_r, oz_r, cruise_feed))
                self._g0_batch(moves_r, timeout=13.0, tag="retry_obs_retreat")
                t_r = time.time()
                while time.time() - t_r < 0.40:
                    self._t_check_abort()
                    time.sleep(0.04)
                if not self._chassis_stopped_now() and not self._wait_chassis_settled(2.5):
                    giveup_reason = "重试前底盘未停稳，已停止重抓并安全复位（未往旧位置重复下压），请停车后重新点绿框"
                    break
                loc = self._relocate_pick_target(u_init, v_init, radius_px=80.0)
                if loc is None:
                    giveup_reason = "物块位置已偏移或在原处未检测到，已停止重抓（未往旧坐标重复下压），请重新点绿框选择当前物块"
                    break
                u, v, Xt, Yt, z_goal, Z_HOVER, z_surf_deproj = loc
                z_contact_plan = float(z_goal) + 12.0
                Z_SURF = round(z_goal + 12.0 + 12.0, 1)
                self._set_task(pick_px=[round(u, 1), round(v, 1)], z_contact_plan=round(z_contact_plan, 2),
                               msg="已锁定物块新中心 (%.1f,%.1f)，预抽真空后柔和下压…" % (u, v))
                # Fresh pre-press reference image & target-specific baseline (never reuse stale first-attempt image)
                i_before, _ = self._get_main_bgr(after_ts=time.time() - 0.05, timeout=0.4)
                # Move above new target at safe hover BEFORE turning pump on and pressing
                z_h_pre = float(Z_HOVER)
                if not self.ik_planar_ok(Xt, Yt, z_h_pre)[0]:
                    z_h_pre = min(-12.0, float(z_goal) + 20.0)
                self._g0_batch([(Xt, Yt, z_h_pre, cruise_feed)], timeout=11.0, tag="retry_hover")
                self._pump_direct(True)
                t_pre = time.time()
                while time.time() - t_pre < 0.35:
                    self._t_check_abort()
                    time.sleep(0.04)
                self._set_task(step="probe", msg="对准新中心匀速压紧密封…")
                self._g0_batch([(Xt, Yt, z_goal, press_feed)], timeout=11.0, tag="retry_relocated_press")
                try:
                    _, _, cz_chk = self._t_pxyz()
                    z_contact = float(cz_chk)
                except Exception:
                    z_contact = float(z_goal)
                self._set_task(z_contact=round(z_contact, 2), z_surf=Z_SURF, z_contact_plan=round(z_contact_plan, 2))
                first_press_done = True

            if not first_press_done:
                self._set_task(step="probe", msg="匀速压紧密封中…")
                z_contact = float(self._g0_wait(Xt, Yt, z_goal, press_feed, timeout=12.0, tag="press")[2])
                self._set_task(z_contact=round(z_contact, 2), z_surf=Z_SURF, z_contact_plan=round(z_contact_plan, 2))
            first_press_done = False

            t_s = time.time()
            while time.time() - t_s < press_hold_s:
                self._t_check_abort()
                time.sleep(0.04)
            _mark("hold")

            self._set_task(step="lift", msg="两段抬升：柔和剥离后快速抬至安全高度…")
            _lmoves = self._two_stage_lift_moves(Xt, Yt, float(z_goal), Z_CARRY, lift_feed,
                                                 float(tn.get("peel_lift_mm", 22.0)), float(tn.get("peel_feed", 7000)))
            z_final = float(self._g0_batch(_lmoves, timeout=11.0, tag="lift_2stage")[2])
            _mark("lift")
            t_lift_done = time.time()
            self._get_main_bgr(after_ts=t_lift_done, timeout=0.25)
            check = self._vision_check_lift(i_before, u, v, z_contact_plan, z_final, z_surf_deproj=z_surf_deproj)
            _mark("verify")
            if check.get("lifted"):
                success = True
                break
            print("%s PICK_EMPTY_ATTEMPT %d/%d score_g=%s score_l=%s" % (
                time.strftime("%H:%M:%S"), attempt + 1, max_attempts, check.get("score_ground"), check.get("score_lift")), flush=True)

        if success:
            self.task_active = False
            self.base_hold = False
            self.task_holding = True
            self._finish_motion_state()
            dt = time.time() - t_pick0
            is_ver = check.get("reason") in ("ok", "depth_ok", "rgb_depth_hybrid_ok")
            verified_tag = ("相机已核验离地" if check.get("reason") == "ok" else "深度测高已核验离地") if is_ver else "已抬起"
            print("%s FAST_PICK_DONE in %.2fs BASE_FREE_AT=%.2fs Z=%.2f verified=%s SEGS[%s]" % (time.strftime("%H:%M:%S"), dt, dt, z_final, check.get("reason"), " ".join(_seg_times)), flush=True)
            self._set_task(state="holding_unverified", step="holding", z_to_surf=None, lift_verified=bool(is_ver),
                           msg="已吸起（%s，Z=%.1f，耗时 %.1f 秒），气泵保持吸附 → 请点第 2 下放置位置" % (verified_tag, z_final, dt))
        else:
            self._pump_direct(False)
            t_r = time.time()
            while time.time() - t_r < 0.25:
                time.sleep(0.05)
            try:
                ox, oy, oz = self.OBS_STANDBY
                if self.ik_planar_ok(ox, oy, oz)[0]:
                    self._g0_wait(ox, oy, oz, 3400, timeout=9.0, tag="fail_standby")
            except Exception:
                pass
            self.task_holding = False
            self.task_active = False
            self.base_hold = False
            self._finish_motion_state()
            dt = time.time() - t_pick0
            print("%s PICK_GIVEUP_IDLE in %.2fs" % (time.strftime("%H:%M:%S"), dt), flush=True)
            fail_msg = giveup_reason if giveup_reason else (
                "尝试 %d 次（含重新定位中心）仍未检测到物块离地，已自动关泵并复位空闲；请检查后重新点选当前绿框目标" % max_attempts)
            self._set_task(state="idle", step="idle", z_to_surf=None, holding=False, lift_verified=False,
                           msg=fail_msg)

    def _place_plan(self, u, v, zc):
        """Compute (Xd, Yd, z_place, z_carry_ok) for placement, or raise RuntimeError with user-readable reason.
        v1238: place_ground_fix=1 intersects click ray with true local ground/clicked surface depth (eliminates 40~75mm inward parallax pull).
        """
        pr_z = self._get_tune().get("place_release_z")
        Xd, Yd, z_pl_new, z_co_new, z_surf_t, leg = self.place_surface_plan(u, v)
        if z_pl_new is not None:
            z_place = float(z_pl_new)
            z_carry_ok = float(z_co_new)
        else:
            if pr_z is not None:
                z_place = max(-45.0, min(15.0, float(pr_z)))
            else:
                z_place = max(-55.0, min(25.0, float(zc) + float(self._get_tune().get("z_place_off", 4.0))))
            z_carry_ok = 32.0
        comp = self._get_place_comp()
        Xd += comp[0]
        Yd += comp[1]
        print("%s PLACE_PLAN_V1238 u=%.1f v=%.1f ground_XY=(%.1f,%.1f) legacy_XY=(%.1f,%.1f) shift=%.1fmm z_surf=%.1f z_place=%.2f" % (
            time.strftime("%H:%M:%S"), u, v, Xd, Yd, leg[0], leg[1], math.hypot(Xd - leg[0], Yd - leg[1]), z_surf_t, z_place), flush=True)
        ok2, w2 = self.ik_planar_ok(Xd, Yd, z_place)
        if not ok2:
            raise RuntimeError("放置点下探高度不可达（X=%.0f Y=%.0f Z=%.1f，%s），请点离臂近一些的空地" % (Xd, Yd, z_place, w2))
        if int(self._get_tune().get("place_ground_fix", 1)) == 0 and self.ik_planar_ok(Xd, Yd, z_carry_ok)[0] is False:
            z_carry_ok = self.max_reachable_z(Xd, Yd, 34.0, z_place)
            if z_carry_ok is None:
                raise RuntimeError("放置点上方安全高度不可达（X=%.0f Y=%.0f）" % (Xd, Yd))
            z_carry_ok = min(34.0, max(z_place + 12.0, z_carry_ok))
        okc, wc = self.ik_planar_ok(Xd, Yd, z_carry_ok)
        if not okc:
            # fallback to nearest reachable carry height above release
            zc2 = self.max_reachable_z(Xd, Yd, 34.0, z_place)
            if zc2 is None or zc2 < z_place + 10.0:
                raise RuntimeError("放置点携带高度不可达（%s），请点更近一些的空地" % wc)
            z_carry_ok = float(zc2)
        return float(Xd), float(Yd), float(z_place), float(z_carry_ok)

    def start_place(self, u, v, key):
        zc = None
        with self.task_lock:
            if self.task_active:
                return {"mode": "task_ack", "ok": False, "error": "任务正在执行中"}
            if self.task_info.get("state") not in ("holding", "holding_unverified") and not self.task_holding:
                return {"mode": "task_ack", "ok": False, "error": "当前未处于已抓取状态，请先点击物块完成抓取"}
            zc = self.task_info.get("z_contact")
            if zc is None:
                zc = -54.0
        # pre-flight plan OUTSIDE lock so nothing blocks task_lock during planning/IK
        try:
            Xd, Yd, z_place, z_carry_ok = self._place_plan(u, v, float(zc))
        except Exception as e:
            return {"mode": "task_ack", "ok": False, "error": str(e)[:130]}

        with self.task_lock:
            if self.task_active:
                return {"mode": "task_ack", "ok": False, "error": "任务正在执行中"}
            self.task_active = True
            self.base_hold = True
            self.task_abort = False
        # _set_task AFTER releasing task_lock (no nested lock acquisition)
        self._set_task(place_px=[round(u, 1), round(v, 1)], state="placing", step="approach",
                       msg="开始放置：高空移向放置点 (X=%.0f Y=%.0f)…" % (Xd, Yd))
        with self.target_lock:
            self.enabled_conns.add(key)
            self.conn_seen[key] = time.time()
            self._active_task_key = key
        self.task_thread = threading.Thread(target=self._run_place_safe, args=(Xd, Yd, z_place, z_carry_ok, float(u), float(v)), daemon=True)
        self.task_thread.start()
        return {"mode": "task_ack", "ok": True, "action": "place"}

    def _run_dry_sim(self, kind):
        """Safe protocol rehearsal mode: exercises full task state machine & telemetry WITHOUT touching serial or pump."""
        if kind == "pick":
            self.dry_sim_lost_box = False
        t0 = time.time()
        steps = [("approach", 0.9), ("probe", 0.8), ("lift", 0.9)] if kind == "pick" else [("approach", 0.8), ("lower", 0.8), ("release", 0.4), ("lift_clear", 0.7)]
        for stp, dur in steps:
            self._set_task(step=stp, msg="[DRY_RUN 模拟] " + stp)
            ts = time.time()
            while time.time() - ts < dur:
                if self.task_abort:
                    self.task_active = False
                    self.base_hold = False
                    self.task_holding = False
                    self._set_task(state="aborted", step="aborted", msg="DRY_RUN 已中止")
                    return
                time.sleep(0.05)
        self.task_active = False
        self.base_hold = False
        dt = time.time() - t0
        if kind == "pick":
            with self.task_lock:
                self.task_holding = True
            self._set_task(state="holding_unverified", step="holding", z_contact=-54.5, lift_verified=True,
                           holding=True, msg="[DRY_RUN 模拟] 已吸起核验离地（未动真机） %.1fs" % dt)
        else:
            with self.task_lock:
                self.task_holding = False
            self._set_task(state="done", step="done", holding=False, place_verified=True, msg="[DRY_RUN 模拟] 轻放完成（未动真机） %.1fs" % dt)

    def _nozzle_xy_inverse_deproj(self, xp_t, yp_t):
        """Exact inverse of _nozzle_xy_from_deproj via fixed-point residual correction."""
        gx, gy = float(xp_t) - float(self.K_CAL[0]), float(yp_t) - float(self.K_CAL[1])
        for _ in range(5):
            xc, yc = self._nozzle_xy_from_deproj(gx, gy)
            gx += (float(xp_t) - xc)
            gy += (float(yp_t) - yc)
        return gx, gy

    def verify_place_depth(self, Xd, Yd, t_after_move=None):
        """Read-only post-place verification: once arm is back near observation standby (unoccluding view), confirm
        a box is actually present near target ground point (Xd, Yd). Catches high-speed cruise transit slip-drop
        where bridge previously reported 'done' even though box fell back at pickup site.
        Returns (True/False/None, info_dict). Never raises, never moves arm or pump."""
        try:
            tn = self._get_tune()
            if int(tn.get("place_verify_check", 1)) != 1:
                return None, {"reason": "disabled"}
            # Only run when arm is clear of target (near observation standby) so depth view is unoccluded
            obs = getattr(self, "OBS_STANDBY", (175.0, -130.0, 32.0))
            cx, cy, cz = self._t_pxyz()
            if math.hypot(cx - float(obs[0]), cy - float(obs[1])) > 55.0:
                return None, {"reason": "arm_near_place_skip", "xy": [round(cx, 1), round(cy, 1)]}
            if vision is None:
                return None, {"reason": "no_vision"}
            t_ref = float(t_after_move or time.time())
            # Wait for at least one fresh depth frame captured after arm stopped moving (up to 1.2s)
            t_w0 = time.time()
            while time.time() - t_w0 < 1.2:
                with vision.lock:
                    dts = float(vision.data.get("d0_ts", 0.0))
                if dts > t_ref + 0.03:
                    break
                time.sleep(0.08)
            with vision.lock:
                dts_now = float(vision.data.get("d0_ts", 0.0))
            if dts_now < t_ref - 0.5 or (time.time() - dts_now) > 1.5:
                return None, {"reason": "stale_depth", "age": round(time.time() - dts_now, 2)}
            gx_e, gy_e = self._nozzle_xy_inverse_deproj(Xd, Yd)
            # Expected box-top center pixel: project (gx_e, gy_e) at BOX-TOP height (ground + ~98mm) so it is directly
            # comparable to DEPTH_BOXES (u, v) which is box-top center at z_top (not ground pixel with parallax offset!).
            a, b, c = self.FLOOR_PLANE_COEF
            z_g = a * gx_e + b * gy_e + c + 98.0
            cal = vision.cal3d
            Rm = np.array(cal["R"], dtype=float)
            tvec = np.array(cal["t"], dtype=float)
            fx, fy, cx0, cy0 = cal["K"]
            pc = Rm.T @ (np.array([gx_e, gy_e, z_g]) - tvec)
            ue, ve = float(pc[0] / pc[2] * fx + cx0), float(pc[1] / pc[2] * fy + cy0)
            # Criterion A: box center from depth_boxes within 68px of expected box pixel
            best_px_d = None
            try:
                db = self.depth_boxes_plan()
                for bx in (db.get("boxes") or []):
                    dpx = math.hypot(float(bx["u"]) - ue, float(bx["v"]) - ve)
                    if best_px_d is None or dpx < best_px_d:
                        best_px_d = dpx
            except Exception:
                best_px_d = None
            st = self.sample_surface_z_deproj(ue, ve, r=12)
            dz_fl = None
            if st is not None:
                dz_fl = float(st["z_med"]) - float(st["floor_pred"])
            hit_a = best_px_d is not None and best_px_d <= 68.0
            hit_b = dz_fl is not None and dz_fl >= 45.0
            info = {"expect_uv": [round(ue, 1), round(ve, 1)], "nearest_box_px_d": (round(best_px_d, 1) if best_px_d is not None else None),
                    "dz_fl_mm": (round(dz_fl, 1) if dz_fl is not None else None)}
            # If both criteria had no valid data at all, report unknown (None) rather than false negative
            if best_px_d is None and dz_fl is None:
                return None, dict(info, reason="no_measurements")
            return bool(hit_a or hit_b), info
        except Exception as e:
            return None, {"reason": "exc:" + str(e)[:60]}

    def _run_place_safe(self, Xd, Yd, z_place, z_carry_ok, u_pl=None, v_pl=None):
        if getattr(self, "dry_run", False):
            return self._run_dry_sim("place")
        t_pl0 = time.time()
        _pseg = []

        def _pmark(name):
            nt = time.time()
            _pseg.append("%s:%.2f" % (name, nt - _pprev[0]))
            _pprev[0] = nt

        _pprev = [t_pl0]
        pump_released = False
        try:
            cx, cy, cz = self._t_pxyz()
            self._update_tel_xyz_cache(cx, cy, cz)
            self._set_task(step="approach", msg="携带物块高空快速移向放置点…")
            if cz < 28.0:
                self._g0_batch([(cx, cy, z_carry_ok, 3000)], timeout=9.0, tag="place_precruise")
            tn = self._get_tune()
            cruise_feed = int(tn["cruise_feed"])
            lift_feed = int(tn["lift_feed"])
            place_feed = int(tn["place_feed"])
            z_cruise_p = max(float(z_carry_ok), float(tn.get("place_cruise_z", 38.0)))
            if self.ik_planar_ok(Xd, Yd, z_cruise_p)[0] is False:
                z_cruise_p = float(z_carry_ok)
            # Moving-base settle gate before lowering box: hover at safe cruise Z, wait for real stillness, recompute ground point
            if not self._chassis_stopped_now():
                self._set_task(step="approach", msg="车未停稳：已在安全高度携物悬停并刹停底盘（保持吸附）…")
                self._g0_batch([(Xd, Yd, z_cruise_p, cruise_feed)], timeout=12.0, tag="place_wait_still_cruise")
                if not self._wait_chassis_settled(2.5):
                    raise RuntimeError("底盘在 2.5 秒内未停稳，已在安全高度取消放置（未松泵，仍保持吸附）")
                if u_pl is not None and v_pl is not None:
                    try:
                        Xd2, Yd2, zp2, zco2 = self._place_plan(u_pl, v_pl, float(self.task_info.get("z_contact") or -54.0))
                        if zp2 is not None and self.ik_planar_ok(Xd2, Yd2, zp2)[0] and self.ik_planar_ok(Xd2, Yd2, z_cruise_p)[0]:
                            print("%s PLACE_RELOCATED_AFTER_STILL old=(%.1f,%.1f) new=(%.1f,%.1f) zp=%.2f" % (
                                time.strftime("%H:%M:%S"), Xd, Yd, Xd2, Yd2, zp2), flush=True)
                            Xd, Yd, z_place = Xd2, Yd2, zp2
                            if zco2 is not None:
                                z_cruise_p = max(z_cruise_p, float(zco2)) if self.ik_planar_ok(Xd, Yd, max(z_cruise_p, float(zco2)))[0] else z_cruise_p
                    except Exception as _e_rp:
                        print("%s PLACE_RECOMP_SKIP %s" % (time.strftime("%H:%M:%S"), str(_e_rp)[:80]), flush=True)
                self._set_task(step="approach", msg="底盘已停稳，开始下降轻放…")

            if int(tn["direct_place"]) == 3:
                # Mode 3: skip separate high cruise stop; go straight from current pose via diagonal to pre-release point, then gentle drop
                z_pre_rel = min(z_cruise_p - 5.0, z_place + 14.0)
                self._g0_batch([(Xd, Yd, z_pre_rel, cruise_feed), (Xd, Yd, z_place, place_feed)],
                               timeout=18.0, tag="place_diag_then_drop")
                _pmark("diag_drop")
            else:
                self._g0_batch([(Xd, Yd, z_cruise_p, cruise_feed)], timeout=12.0, tag="place_approach")
                _pmark("cruise")
            self._set_task(step="lower", msg="柔和降轻放至 Z=%.1f…" % z_place)
            if int(tn["direct_place"]) == 3:
                pass
            elif int(tn["direct_place"]) == 2:
                z_p_low = min(z_cruise_p - 8.0, z_place + 12.0)
                self._g0_batch([(Xd, Yd, z_p_low, max(cruise_feed, 3200)), (Xd, Yd, z_place, place_feed)],
                               timeout=13.0, tag="place_fast_then_soft")
            elif int(tn["direct_place"]) == 1:
                self._g0_batch([(Xd, Yd, z_place, place_feed)], timeout=13.0, tag="place_direct")
            else:
                z_mid = min(z_cruise_p - 3.0, z_place + 20.0)
                moves_low = [(Xd, Yd, z_place, place_feed)] if z_mid <= z_place + 2.0 else [(Xd, Yd, z_mid, 2500), (Xd, Yd, z_place, place_feed)]
                self._g0_batch(moves_low, timeout=13.0, tag="place_lower")
            _pmark("lower")
            self._set_task(step="release", msg="松泵轻放物块…")
            self._pump_direct(False)
            pump_released = True
            with self.task_lock:
                self.task_holding = False
            _pmark("pump_off_cmd")
            t_s = time.time()
            while time.time() - t_s < float(tn["release_wait_s"]):
                self._t_check_abort()
                time.sleep(0.04)
            _pmark("release_wait")
            # 1) Pure vertical lift clear of placed box (M400 physical barrier inside _g0_batch)
            self._set_task(step="lift_clear", msg="吸盘已松泵，正在两段竖直抬离物块…")
            _cl_moves = self._two_stage_lift_moves(Xd, Yd, float(z_place), float(z_cruise_p), lift_feed,
                                                   15.0, float(tn.get("peel_feed", 7000)))
            self._g0_batch(_cl_moves, timeout=11.0, tag="place_lift_clear")
            _pmark("lift_clear")
            # 2) Box is on ground & cup is clear above it -> release chassis immediately (arm task stays active for retract lock)
            t_base_free = time.time()
            with self.task_lock:
                self.base_hold = False
            self._update_tel_xyz_cache(Xd, Yd, z_cruise_p)
            self._set_task(step="air_ret", msg="物块已轻放、吸盘已抬离——底盘现在可以行驶；臂正在半空退位并做放置复检…")

            # 3) Background horizontal return in free air (no longer blocks chassis)
            retreat_xy = tn.get("retreat_xy")
            tx_r, ty_r = Xd, Yd
            tz_r = z_cruise_p
            if int(tn.get("no_obs_return", 0)) == 0 and (not isinstance(retreat_xy, (list, tuple)) or len(retreat_xy) != 2):
                tx_r, ty_r = self.OBS_STANDBY[0], self.OBS_STANDBY[1]
                tz_r = self.OBS_STANDBY[2]
            if isinstance(retreat_xy, (list, tuple)) and len(retreat_xy) == 2:
                rx_c, ry_c = float(retreat_xy[0]), float(retreat_xy[1])
                if self.ik_planar_ok(rx_c, ry_c, z_cruise_p)[0]:
                    tx_r, ty_r, tz_r = rx_c, ry_c, z_cruise_p
            try:
                if math.hypot(tx_r - Xd, ty_r - Yd) > 2.0:
                    self._g0_batch([(tx_r, ty_r, tz_r, cruise_feed)], timeout=12.0, tag="place_air_ret")
            except Exception as ee:
                print("%s PLACE_STANDBY_SKIP %s" % (time.strftime("%H:%M:%S"), str(ee)[:80]), flush=True)
            with self.task_lock:
                self.task_active = False
                self.base_hold = False
            self._finish_motion_state()
            dt = time.time() - t_pl0
            dt_free = t_base_free - t_pl0
            _pmark("air_ret")
            t_pl_end = time.time()
            print("%s FAST_PLACE_DONE in %.2fs BASE_FREE_AT=%.2fs PSEGS[%s]" % (time.strftime("%H:%M:%S"), dt, dt_free, " ".join(_pseg)), flush=True)
            pv, pv_info = self.verify_place_depth(Xd, Yd, t_after_move=t_pl_end)
            dt_v = time.time() - t_pl0
            print("%s PLACE_VERIFY ok=%s %s" % (time.strftime("%H:%M:%S"), pv, json.dumps(pv_info, ensure_ascii=False)), flush=True)
            if pv is False:
                msg_done = ("放置动作已完成，但深度复检未在目标位置检测到物块（可能高速搬运途中滑落）！请查看画面确认物块位置（耗时 %.1f 秒）" % dt_v)
            elif pv is True:
                msg_done = "放置完成！深度复检已确认物块到位（耗时 %.1f 秒），可继续点选新物块" % dt_v
            else:
                msg_done = "放置完成！物块已轻放（耗时 %.1f 秒），可继续点选新物块" % dt_v
            self._set_task(state="done", step="done", z_to_surf=None, place_px=self.task_info.get("place_px"),
                           place_verified=pv, msg=msg_done)
        except Exception as e:
            es = str(e)
            with self.task_lock:
                self.task_active = False
                self.base_hold = False
                if pump_released:
                    self.task_holding = False
            self._finish_motion_state()
            if es == "__TASK_ABORT__":
                self._set_task(state="aborted", step="aborted",
                               msg="放置已中止（%s）" % ("已松泵" if pump_released else "气泵保持原状态防掉落"))
            else:
                self._set_task(state="error", step="error",
                               msg="放置中断：" + es[:110] + ("（已松泵）" if pump_released else "（气泵保持开启防掉落；若空吸可点气泵关泵解锁）"))

    # ---------------- Low-latency backpressured position stream + tail-seal ----------------
    def pump_match(self):
        """STREAM while R_TO targets arrive within p_idle_s (no deadband / fine zones in drag):
           send next_R = planned_R + clamp(target + lead - planned_R, +-p_max_step) at up to p_hz Hz,
           gated by in_flight < p_inflight_max so planner queue NEVER backs up beyond N blocks.
           On release (idle > p_idle_s or DRAG_END): emit AT MOST ONE exact target tail block, then
           latch p_settled=True and stay 100% silent until the next R_TO. Zero limit-cycle jitter.
        """
        now = time.time()
        with self.lock:
            if self.task_active:
                return   # task runner owns motion during G0 sequence
            if self.s is None or not self.s.is_open:
                return
            if self.in_flight > 0 and (now - self.last_rx_ts) > 0.45:
                with self.cond:
                    self.in_flight = 0
            with self.target_lock:
                active = bool(self.enabled_conns) and (self.target_R is not None)
                if not active:
                    self.p_settled = True
                    return
                target = self.target_R
                age = now - self.p_last_target_ts
                vel = self.p_vel
                settled = self.p_settled

            if self.planned_R is None:
                self.planned_R = self.last_real_R if self.last_real_R is not None else target

            if age >= self.p_idle_s:
                if settled:
                    return
                with self.cond:
                    infl = self.in_flight
                if infl > self.p_inflight_max + 1:
                    return
                next_R = round(max(R_MIN, min(R_MAX, target)), 2)
                if abs(next_R - self.planned_R) >= 0.08:
                    feed = int(max(1800, min(4800, self.base_deg_s * 60 * 1.5)))
                    self._write_only("G2202 N0 V%.2f F%d" % (next_R, feed))
                    self.planned_R = next_R
                    self.last_p_send_ts = now
                    self.pump_count += 1
                    self.pump_last_ts = now
                with self.target_lock:
                    if now - self.p_last_target_ts >= self.p_idle_s:
                        self.p_settled = True
                return

            # STREAM mode
            if now - self.last_p_send_ts < (1.0 / self.p_hz) * 0.85:
                return
            with self.cond:
                infl = self.in_flight
            if infl >= self.p_inflight_max:
                return
            eff = max(R_MIN, min(R_MAX, target + max(-6.0, min(6.0, self.p_lead_s * vel))))
            step = max(-self.p_max_step, min(self.p_max_step, eff - self.planned_R))
            if abs(step) < 0.05:
                return
            next_R = round(max(R_MIN, min(R_MAX, self.planned_R + step)), 2)
            if abs(next_R - self.planned_R) < 0.04:
                return
            feed = int(max(1800, min(4800, self.base_deg_s * 60 * 1.5)))
            self._write_only("G2202 N0 V%.2f F%d" % (next_R, feed))
            self.planned_R = next_R
            self.last_p_send_ts = now
            self.pump_count += 1
            self.pump_last_ts = now

    def pump_worker(self):
        while True:
            time.sleep(0.004)
            try:
                with self.lock:
                    eng = self.pump_engine
                if eng == "servo":
                    self.pump_servo()
                else:
                    self.pump_match()
            except Exception:
                pass

    # ---------------- Manual single-axis moves (strict whitelist) ----------------
    def move(self, axis, delta, key):
        if self.task_active:
            return {"mode": "refused", "error": "抓放任务执行中"}
        with self.lock:
            if self.s is None or not self.s.is_open:
                raise RuntimeError("serial closed")
            with self.target_lock:
                allowed = key in self.enabled_conns
            if not allowed:
                return {"mode": "refused", "error": "ARM_OFF: enable motion first"}
            if axis not in ("X", "Y", "Z") or not (0.0 < abs(delta) <= MAX_STEP_MM):
                return {"mode": "refused", "error": "step out of limits"}
            cmd = "G2204 %s%.2f F1000" % (axis, delta)
            r = self._query(cmd, 0.6)
            ok = "ok" in r["raw"].lower() and "unreachable" not in r["raw"].lower()
            return {"mode": "ack", "polar": False, "ok": ok, "cmd": cmd,
                    "reply": r["raw"], "error": self.last_error, "ts": r["ts"]}

    def move_polar(self, axis, delta, key):
        if self.task_active:
            return {"mode": "refused", "error": "抓放任务执行中"}
        with self.lock:
            if self.s is None or not self.s.is_open:
                raise RuntimeError("serial closed")
            with self.target_lock:
                allowed = key in self.enabled_conns
            if not allowed:
                return {"mode": "refused", "error": "ARM_OFF: enable motion first"}
            limit = 3.0 if axis == "R" else MAX_STEP_MM
            if axis not in ("S", "R") or not (0.0 < abs(delta) <= limit):
                return {"mode": "refused", "error": "polar step out of limits"}
            cmd = "G2205 %s%.2f F1000" % (axis, delta)
            r = self._query(cmd, 0.6)
            ok = "ok" in r["raw"].lower() and "unreachable" not in r["raw"].lower()
            if ok and axis == "R" and self.planned_R is not None:
                self.planned_R += delta
                with self.target_lock:
                    self.target_R = self.planned_R
                self.step_acc = 0.0
            return {"mode": "ack", "polar": True, "ok": ok,
                    "cmd": cmd, "reply": r["raw"], "error": self.last_error, "ts": r["ts"]}

    # ---------------- Telemetry (pure RAM + digital pins only) ----------------
    def telemetry(self, full=False):
        if self.task_active:
            # Task runner owns serial bus exclusively during fast G0+M400 batches.
            # Serve cached position/state so browser UI stays live without injecting serial queries.
            with self.lock:
                cached = dict(self.tel_cache or {})
            out = dict(cached)
            out["mode"] = "telemetry"
            out["ts"] = time.time()
            out["full"] = full
            with self.target_lock:
                out["target_R"] = None if self.target_R is None else round(self.target_R, 2)
            with self.lock:
                out["planned_R"] = None if self.planned_R is None else round(self.planned_R, 2)
                out["error"] = self.last_error
            try:
                if vision is not None:
                    out["radar"] = vision.radar_summary()
            except Exception:
                pass
            return out
        out = {"mode": "telemetry", "ts": time.time(), "full": full}
        for c in (REFRESH_CMDS if full else ["P2220"]):
            with self.lock:
                if self.s is None or not self.s.is_open:
                    return None
                item = self._query(c, 0.15)
            if full:
                time.sleep(0.005)
            if c == "P2220":
                xyz = parse_xyz(item["raw"])
                if xyz:
                    out["xyz"] = xyz
                    out["polar"] = polar_from_xyz(xyz)
                    real_R = out["polar"]["R"]
                    self.last_real_R = real_R
                    self.last_real_ts = time.time()
                    with self.lock:
                        self.S = out["polar"]["S"]
                        with self.target_lock:
                            idle = self.target_R is None and not self.enabled_conns
                        if self.planned_R is None or idle:
                            self.planned_R = real_R
            elif c in ("P2231", "P2233", "P2234") or c.startswith("M2203"):
                m = V_RE.search(item["raw"])
                if m:
                    v = float(m.group(1))
                    out[c.replace(" ", "_")] = int(v) if v.is_integer() else v
        with self.target_lock:
            out["target_R"] = None if self.target_R is None else round(self.target_R, 2)
        with self.lock:
            out["planned_R"] = None if self.planned_R is None else round(self.planned_R, 2)
            out["error"] = self.last_error
        try:
            if vision is not None:
                out["radar"] = vision.radar_summary()
        except Exception:
            pass
        with self.lock:
            self.tel_cache = dict(out)
        return out


arm = ArmSerial()


class VisionAssist:
    """Background ROS2 sensor reader: main D435 (color+aligned depth), side D435 (color+aligned depth), /scan lidar."""
    def __init__(self):
        self.ok = False
        self.lock = threading.Lock()
        self.data = {}
        self.cal3d = None
        try:
            for sp in ("/opt/ros/humble/lib/python3.10/site-packages", "/opt/ros/humble/local/lib/python3.10/dist-packages"):
                if os.path.isdir(sp) and sp not in __import__("sys").path:
                    __import__("sys").path.append(sp)
            import json as _json
            cal_path = os.path.join(CONFIG_DIR, "calib_3d_v2.json")
            with open(cal_path, "r", encoding="utf-8") as f:
                self.cal3d = _json.load(f)
            self._start_ros()
            self.ok = True
        except Exception as e:
            print("VISION_INIT_WARN:", e, flush=True)

    def _build_ros_session(self):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image, CameraInfo, LaserScan
        from nav_msgs.msg import Odometry
        from rclpy.signals import SignalHandlerOptions
        self._ros_gen = getattr(self, "_ros_gen", 0) + 1
        gen = self._ros_gen
        ctx = Context()
        try:
            rclpy.init(args=None, context=ctx, signal_handler_options=SignalHandlerOptions.NO)
        except TypeError:
            rclpy.init(args=None, context=ctx)
        node = rclpy.create_node("arm_bridge_vision_assist_g%d" % gen, context=ctx)
        executor = SingleThreadedExecutor(context=ctx)
        executor.add_node(node)
        self.ctx = ctx
        self.node = node
        self.executor = executor
        q = qos_profile_sensor_data

        def cb_c(key):
            def f(m):
                a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
                bgr = a[:, :, ::-1].copy() if m.encoding == "rgb8" else a.copy()
                with self.lock:
                    self.data[key] = bgr
                    self.data[key + "_ts"] = time.time()
            return f

        def cb_d(key):
            def f(m):
                d = np.frombuffer(m.data, np.uint16).reshape(m.height, m.width).copy()
                with self.lock:
                    self.data[key] = d
                    self.data[key + "_ts"] = time.time()
            return f

        def cb_k(key):
            def f(m):
                with self.lock:
                    self.data[key] = (m.k[0], m.k[4], m.k[2], m.k[5])
            return f

        node.create_subscription(Image, "/camera/color/image_raw", cb_c("c0"), q)
        node.create_subscription(Image, "/camera/aligned_depth_to_color/image_raw", cb_d("d0"), q)
        node.create_subscription(CameraInfo, "/camera/color/camera_info", cb_k("k0"), q)
        node.create_subscription(Image, "/camera/cam_arm/color/image_raw", cb_c("cs"), q)
        node.create_subscription(Image, "/camera/cam_arm/aligned_depth_to_color/image_raw", cb_d("ds"), q)
        node.create_subscription(CameraInfo, "/camera/cam_arm/color/camera_info", cb_k("ks"), q)

        def cb_scan(m):
            angs = np.arange(len(m.ranges)) * m.angle_increment + m.angle_min
            rs = np.array(m.ranges, dtype=float)
            with self.lock:
                self.data["scan"] = (angs, rs, m.range_min, m.range_max, m.header.frame_id)
        node.create_subscription(LaserScan, "/scan", cb_scan, q)

        def cb_odom(m):
            with self.lock:
                self.data["odom"] = (float(m.twist.twist.linear.x), float(m.twist.twist.linear.y),
                                     float(m.twist.twist.angular.z), float(m.pose.pose.position.x),
                                     float(m.pose.pose.position.y), time.time())
        node.create_subscription(Odometry, "/odom", cb_odom, q)

    def _close_ros_session(self):
        ex, nd, cx = self.executor, self.node, self.ctx
        for fn in (
            lambda: ex.remove_node(nd),
            lambda: nd.destroy_node(),
            lambda: ex.shutdown(timeout_sec=0.5),
            lambda: cx.shutdown(),
        ):
            try:
                fn()
            except Exception:
                pass

    def _start_ros(self):
        self._build_ros_session()

        def loop():
            err_n = 0
            with self.lock:
                last_d0_ts = float(self.data.get("d0_ts", 0.0))
            last_change_wall = time.time()
            rebuild_hist = []
            while True:
                try:
                    self.executor.spin_once(timeout_sec=0.2)
                except Exception as e:
                    err_n += 1
                    if err_n <= 10 or err_n % 50 == 0:
                        print("VISION_ROS_SPIN_ERR n=%d %s: %s" % (err_n, type(e).__name__, str(e)[:200]), flush=True)
                    time.sleep(0.2)

                with self.lock:
                    cur_d0_ts = float(self.data.get("d0_ts", 0.0))
                now_t = time.time()
                if cur_d0_ts != last_d0_ts and cur_d0_ts > 0.0:
                    last_d0_ts = cur_d0_ts
                    last_change_wall = now_t
                    continue

                # Self-heal FastDDS subscriber death: in-process Context rebuild proved ineffective
                # (2026-12-31: 100 consecutive in-process rebuilds all received 0 frames while fresh
                # processes received ~14Hz immediately). Exit process so systemd Restart=always
                # recreates the whole bridge with a clean DDS context. Arm serial is never commanded.
                if now_t - last_change_wall > 15.0:
                    import sys as _sys
                    print("VISION_PROCESS_RESTART reason=no_depth_for_15s exit_for_clean_systemd_restart (in-process rebuild disabled)", flush=True)
                    try:
                        _sys.stdout.flush()
                        _sys.stderr.flush()
                    except Exception:
                        pass
                    os._exit(1)
        threading.Thread(target=loop, name="vision-ros", daemon=True).start()

    def radar_summary(self):
        with self.lock:
            sc = self.data.get("scan")
        if not sc:
            return None
        angs, rs, rmin, rmax, fid = sc
        import math as _m
        valid = np.isfinite(rs) & (rs > rmin + 0.01) & (rs < 4.0)
        # forward sector: angles within +-25 deg of 0 (lidar forward)
        fwd = valid & (np.abs(np.degrees(angs)) < 25.0)
        out = {"frame": fid}
        if fwd.any():
            idx = np.argmin(np.where(fwd, rs, 1e9))
            out["fwd_min_m"] = round(float(rs[idx]), 2)
            out["fwd_ang_deg"] = round(float(np.degrees(angs[idx])), 1)
        close = valid & (rs < 0.6)
        out["near_pts"] = int(close.sum())
        return out

    def side_mouth_and_surface(self):
        """Measure vertical gap from white suction mouth bottom to object top directly below it.
        Uses side level camera + its real depth (pinhole Y_cam diff). Color-agnostic surface detection:
        finds the first stable depth plateau in a narrow strip directly below the mouth, backed up by color edge."""
        import numpy as _np
        with self.lock:
            c = self.data.get("cs")
            d = self.data.get("ds")
            k = self.data.get("ks")
        if c is None or d is None or k is None:
            return None
        c = c.copy(); d = d.copy()
        fx, fy, cx, cy = k
        b, g, r = c[:,:,0].astype(int), c[:,:,1].astype(int), c[:,:,2].astype(int)
        # White suction mouth: bright near-neutral pixels at close range (< 520mm) above y=370
        dv_full = d.astype(int)
        near = (dv_full > 80) & (dv_full < 520)
        white = (b > 110) & (g > 110) & (_np.abs(b - r) < 28) & near
        white &= (np.arange(480)[:, None] > 15) & (np.arange(480)[:, None] < 370)
        white &= (np.arange(640)[None, :] > 30) & (np.arange(640)[None, :] < 610)
        import cv2 as _cv2
        nlab, labels, stats, _ = _cv2.connectedComponentsWithStats(white.astype(_np.uint8), connectivity=8)
        best = None
        for i in range(1, nlab):
            x, y, w, h, area = stats[i]
            if area > 40 and (best is None or area > best[0]):
                best = (area, i)
        if not best:
            return None
        ys, xs = _np.where(labels == best[1])
        y_mouth = float(_np.percentile(ys, 96))
        bsel = ys >= y_mouth - 6
        u_mouth = float(xs[bsel].mean())
        dmv = d[ys[bsel], xs[bsel]]
        dmv = dmv[(dmv > 80) & (dmv < 800)]
        d_mouth = float(_np.median(dmv)) if len(dmv) else None
        if not d_mouth:
            return None

        # Narrow vertical strip directly below mouth
        u0, u1 = max(0, int(u_mouth) - 15), min(640, int(u_mouth) + 16)
        # Start just below mouth (skip 12px so mouth's own side edge never counts)
        y_start = int(y_mouth) + 12
        rows_y, rows_d = [], []
        for yy in range(y_start, 478, 2):
            seg_d = d[yy:yy+2, u0:u1].reshape(-1)
            vd = seg_d[(seg_d > 80) & (seg_d < 2500)]
            if len(vd) < 6:
                continue
            rows_y.append(float(yy))
            rows_d.append(float(_np.median(vd)))
        if len(rows_y) < 3:
            return None
        # Surface = first row with near depth (< 600mm, object vs distant background > 900mm or void)
        # sustained over >= 3 consecutive valid rows with tight spread (< 50mm)
        y_surf = None
        d_surf = None
        for idx_r in range(len(rows_y) - 2):
            w3 = rows_d[idx_r:idx_r+3]
            if all(dd < 600.0 for dd in w3) and (max(w3) - min(w3) < 50.0):
                y_surf = rows_y[idx_r]
                d_surf = float(_np.median(w3))
                break
        if y_surf is None or d_surf is None:
            return None
        # Mouth bottom is slightly above detected surface; subtract 2px guard for surface near-edge
        Y_mouth = (y_mouth - cy) * d_mouth / fy
        Y_surf = (y_surf - cy) * d_surf / fy
        dz = float(Y_surf - Y_mouth)
        return {"dz": round(dz, 1), "u_mouth": round(u_mouth, 1), "y_mouth": round(y_mouth, 1),
                "y_surf": round(y_surf, 1), "d_mouth": round(d_mouth, 1), "d_surf": round(d_surf, 1)}

vision = VisionAssist()


def handle_sync(msg, key):
    s = str(msg).strip().upper()
    s = re.sub(r"\s+", " ", s)
    if not s:
        return None
    if s == "DRY_RUN_ON":
        with arm.task_lock:
            if arm.task_active:
                return {"mode": "dry_run", "ok": False, "error": "task busy"}
            arm.dry_run = True
        return {"mode": "dry_run", "ok": True, "dry_run": True}
    if s == "DRY_RUN_OFF":
        with arm.task_lock:
            arm.dry_run = False
            arm.dry_sim_lost_box = False
            is_dry_hold = (arm.task_info.get("state") in ("holding_unverified", "holding")
                           and "DRY_RUN" in str(arm.task_info.get("msg", "")))
            if is_dry_hold:
                arm.task_holding = False
            if is_dry_hold or "DRY_RUN" in str(arm.task_info.get("msg", "")):
                arm.task_info.update({"state": "idle", "step": "idle", "holding": bool(arm.task_holding),
                                      "lift_verified": False, "msg": "DRY_RUN 已退出，恢复真机空闲", "ts": time.time()})
        return {"mode": "dry_run", "ok": True, "dry_run": False}
    if s == "TUNE_GET":
        tn = arm._get_tune()
        comp = arm._get_place_comp()
        return {"mode": "tune", "ok": True, "tune": dict(tn), "place_comp": list(comp)}
    if s == "RETREAT_OFF":
        arm._get_tune()["retreat_xy"] = None
        return {"mode": "tune", "ok": True}
    m_rt = re.match(r"^RETREAT_XY\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)$", s)
    if m_rt:
        rx_t, ry_t = float(m_rt.group(1)), float(m_rt.group(2))
        arm._get_tune()["retreat_xy"] = [rx_t, ry_t]
        return {"mode": "tune", "ok": True, "retreat_xy": [rx_t, ry_t]}
    m_tn = re.match(r"^TUNE\s+([A-Z_]+)\s+(-?\d+(?:\.\d+)?)$", s)
    if m_tn:
        k_t, v_t = m_tn.group(1), float(m_tn.group(2))
        ranges = {
            "DIRECT_PRESS": (0, 3, "direct_press", int),
            "DIRECT_PLACE": (0, 3, "direct_place", int),
            "NO_OBS_RETURN": (0, 1, "no_obs_return", int),
            "Z_HOVER_OFF": (8.0, 28.0, "z_hover_off", float),
            "Z_PLACE_OFF": (2.0, 14.0, "z_place_off", float),
            "PLACE_CRUISE_Z": (28.0, 50.0, "place_cruise_z", float),
            "PLACE_RELEASE_Z": (-45.0, -34.0, "place_release_z", float),
            "PRESS_FEED": (850, 6000, "press_feed", int),
            "PLACE_FEED": (850, 6000, "place_feed", int),
            "PRESS_HOLD_S": (0.18, 1.2, "press_hold_s", float),
            "RELEASE_WAIT_S": (0.15, 0.8, "release_wait_s", float),
            "LIFT_FEED": (2000, 30000, "lift_feed", int),
            "PEEL_FEED": (4000, 14000, "peel_feed", int),
            "PEEL_LIFT_MM": (8.0, 35.0, "peel_lift_mm", float),
            "CRUISE_FEED": (2000, 30000, "cruise_feed", int),
            "Z_SURFACE_ADAPT": (0, 1, "z_surface_adapt", int),
            "FLOOR_CLICK_GUARD": (0, 1, "floor_click_guard", int),
            "PLACE_GROUND_FIX": (0, 1, "place_ground_fix", int),
            "PLACE_Z_ADAPT": (0, 1, "place_z_adapt", int),
            "KCAL_DX": (-15.0, 15.0, "kcal_dx", float),
            "KCAL_DY": (-15.0, 15.0, "kcal_dy", float),
            "PICK_CENTER_SNAP": (0, 1, "pick_center_snap", int),
            "PICK_SNAP_RADIUS_PX": (0.0, 120.0, "pick_snap_radius_px", float),
            "PLACE_VERIFY_CHECK": (0, 1, "place_verify_check", int),
            "PICK_MAX_RETRIES": (0, 2, "pick_max_retries", int),
        }
        if k_t in ranges:
            lo_r, hi_r, field, caster = ranges[k_t]
            if not (lo_r <= v_t <= hi_r):
                return {"mode": "tune", "ok": False, "error": "value out of range [%s,%s]" % (lo_r, hi_r)}
            arm._get_tune()[field] = caster(v_t)
            return {"mode": "tune", "ok": True, "tune": dict(arm._get_tune())}
        if k_t in ("PLACE_COMP_X", "PLACE_COMP_Y"):
            if not (-25.0 <= v_t <= 25.0):
                return {"mode": "tune", "ok": False, "error": "place_comp must be within +/-25mm"}
            c = arm._get_place_comp()
            c[0 if k_t == "PLACE_COMP_X" else 1] = v_t
            return {"mode": "tune", "ok": True, "place_comp": list(c)}
        return {"mode": "tune", "ok": False, "error": "unknown tune key"}
    m_uv2 = re.match(r"^UV2PLAN\s+(\d+(?:\.\d+)?)\s+(\d+(?:\.\d+)?)$", s)
    if m_uv2:
        uu, vv = float(m_uv2.group(1)), float(m_uv2.group(2))
        xp, yp, zg, zh, dm, zs = arm.pick_surface_plan(uu, vv)
        return {"mode": "uv2plan", "ok": True, "X": round(xp, 3), "Y": round(yp, 3),
                "z_goal": round(zg, 2), "z_hover": round(zh, 2)}
    m_pxy = re.match(r"^PICK_AT_XY\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)$", s)
    if m_pxy:
        return arm.start_pick_xy(float(m_pxy.group(1)), float(m_pxy.group(2)), key)
    m_plxy = re.match(r"^PLACE_AT_XY\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)$", s)
    if m_plxy:
        return arm.start_place_xy(float(m_plxy.group(1)), float(m_plxy.group(2)), key)
    if s == "DEPTH_BOXES":
        # Always available, INCLUDING during pick/place tasks; serve fresh background cache for instant reply
        cache = getattr(arm, "_db_cache", None)
        cache_wall = float(getattr(arm, "_db_cache_wall", 0.0))
        if cache is not None and (time.time() - cache_wall) < 0.45:
            return cache
        res = arm.depth_boxes_plan()
        arm._db_cache = res
        arm._db_cache_wall = time.time()
        return res
    if s == "CARRY_CHECK":
        # Read-only carry-state check for BT carry monitor during chassis transit. Never moves arm, no serial write.
        # Returns carry_ok=True (never aborts) when not expected to carry (before pick, after place, during arm task).
        with arm.task_lock:
            if arm.task_active:
                return {"mode": "carry_check", "ok": True, "carry_ok": True, "armed": False, "busy": True, "ts": time.time()}
        if getattr(arm, "dry_run", False):
            with arm.task_lock:
                h = bool(arm.task_holding)
                lost = bool(getattr(arm, "dry_sim_lost_box", False))
            return {"mode": "carry_check", "ok": True, "carry_ok": (not h) or (not lost), "armed": h,
                    "holding": (h and not lost), "reason": "dry_run_state", "ts": time.time()}
        with arm.task_lock:
            if not arm.task_holding:
                return {"mode": "carry_check", "ok": True, "carry_ok": True, "armed": False, "holding": False,
                        "reason": "not_carrying_expected", "ts": time.time()}
            tk = dict(arm.task_info)
        uv = tk.get("pick_px")
        u_c, v_c = (float(uv[0]), float(uv[1])) if isinstance(uv, (list, tuple)) and len(uv) == 2 else (300.0, 380.0)
        z_surf_d = float(tk.get("z_surf_deproj") or -123.1)
        zc_plan = tk.get("z_contact_plan")
        zc_plan = float(zc_plan) if zc_plan is not None else (z_surf_d + float(arm.K_CAL[2]))
        with arm.lock:
            tc = dict(arm.tel_cache or {})
        xyz_c = tc.get("xyz") or {}
        z_end = float(xyz_c.get("Z", zc_plan + 82.5))
        res = arm._depth_check_lift(u_c, v_c, zc_plan, z_end, z_surf_deproj=z_surf_d)
        lifted = bool(res.get("lifted"))
        return {"mode": "carry_check", "ok": True, "carry_ok": lifted, "armed": True, "holding": lifted,
                "reason": res.get("reason"), "z_med": res.get("score_ground"), "z_expected": round(z_surf_d + (z_end - zc_plan), 1),
                "ts": time.time()}
    if s == "CARRY_SIM_DROP":
        # ONLY allowed in DRY_RUN simulation: simulate physical box loss while software still thinks holding=true!
        if not getattr(arm, "dry_run", False):
            return {"mode": "carry_sim_drop", "ok": False, "error": "only allowed in DRY_RUN"}
        with arm.task_lock:
            arm.dry_sim_lost_box = True
            arm.task_info.update({"msg": "[DRY_RUN 模拟] 物理掉盒(桥内 holding 标志仍为 true)", "ts": time.time()})
        return {"mode": "carry_sim_drop", "ok": True}
    m_pp = re.match(r"^PLACE_PLAN_AT\s+(\d+(?:\.\d+)?)\s+(\d+(?:\.\d+)?)$", s)
    if m_pp:
        up, vp = float(m_pp.group(1)), float(m_pp.group(2))
        try:
            Xd, Yd, zp, zco, zst, leg = arm.place_surface_plan(up, vp)
            ok_lo = arm.ik_planar_ok(Xd, Yd, zp)[0]
            ok_hi = arm.ik_planar_ok(Xd, Yd, zco)[0]
            return {"mode": "place_plan", "ok": bool(ok_lo and ok_hi), "X": round(Xd, 2), "Y": round(Yd, 2),
                    "z_place": round(zp, 2), "z_carry": round(zco, 2), "z_surf": round(zst, 2),
                    "legacy_X": leg[0], "legacy_Y": leg[1], "shift_mm": round(math.hypot(Xd - leg[0], Yd - leg[1]), 2),
                    "ik_lo": bool(ok_lo), "ik_hi": bool(ok_hi)}
        except Exception as e:
            return {"mode": "place_plan", "ok": False, "error": str(e)[:120]}
    m_kp = re.match(r"^PICK_PLAN_AT\s+(\d+(?:\.\d+)?)\s+(\d+(?:\.\d+)?)$", s)
    if m_kp:
        up, vp = float(m_kp.group(1)), float(m_kp.group(2))
        try:
            u_fin, v_fin, zres, snap_meta = arm.snap_pick_uv(up, vp)
            if zres["floor_reject"]:
                return {"mode": "pick_plan", "ok": False, "floor_reject": True, "error": "点击处为平坦地面", "detail": zres["detail"],
                        "u_in": round(up, 1), "v_in": round(vp, 1), "snapped": False}
            xp, yp, zg, zh, dm, zc = arm.pick_surface_plan(u_fin, v_fin, z_plane=zres["z_plane"])
            ok_lo = arm.ik_planar_ok(xp, yp, zg)[0]
            ok_hi = arm.ik_planar_ok(xp, yp, zh)[0]
            return {"mode": "pick_plan", "ok": bool(ok_lo and ok_hi), "X": round(xp, 2), "Y": round(yp, 2),
                    "u": round(u_fin, 1), "v": round(v_fin, 1),
                    "u_in": round(up, 1), "v_in": round(vp, 1),
                    "snapped": bool(snap_meta.get("snapped")), "snap_shift_px": snap_meta.get("snap_shift_px", 0.0),
                    "center_method": snap_meta.get("center_method"),
                    "z_goal": round(zg, 2), "z_hover": round(zh, 2), "z_plane": round(float(zres["z_plane"]), 2),
                    "adapted": bool(zres["adapted"]), "detail": zres["detail"], "ik_lo": bool(ok_lo), "ik_hi": bool(ok_hi)}
        except Exception as e:
            return {"mode": "pick_plan", "ok": False, "error": str(e)[:120]}
    m_pick = re.match(r"^PICK_AT\s+(\d+(?:\.\d+)?)\s+(\d+(?:\.\d+)?)$", s)
    if m_pick:
        return arm.start_pick(float(m_pick.group(1)), float(m_pick.group(2)), key)
    m_place = re.match(r"^PLACE_AT\s+(\d+(?:\.\d+)?)\s+(\d+(?:\.\d+)?)$", s)
    if m_place:
        return arm.start_place(float(m_place.group(1)), float(m_place.group(2)), key)
    if s == "TASK_ABORT":
        with arm.task_lock:
            if arm.task_active:
                arm.task_abort = True
        return {"mode": "task_ack", "ok": True, "action": "abort"}
    if s == "TASK_RESET":
        with arm.task_lock:
            if arm.task_active:
                return {"mode": "task_ack", "ok": False, "error": "busy"}
        # Explicit reset: turn pump OFF safely and clear holding so user is never locked out
        try:
            arm._t_q("M2231 V0", 0.5)
        except Exception:
            pass
        with arm.task_lock:
            arm.base_hold = False
            arm.task_holding = False
            arm.task_info.update({"state": "idle", "step": "idle", "holding": False, "msg": "已重置并关闭气泵，可重新点选物块", "ts": time.time()})
        return {"mode": "task_ack", "ok": True, "action": "reset"}
    m_az = re.match(r"^AIR_Z_TEST\s+(\d+(?:\.\d+)?)\s+(\d+)$", s)
    if m_az:
        # High-open-air vertical Z speed probe at standby XY column only (Z in [5,55], far above box tops ~ -42.5).
        # Uses standard _g0_batch G90+G0+M400 only; ZERO EEPROM writes, ZERO M205 B changes.
        z_top, feed = float(m_az.group(1)), int(m_az.group(2))
        if not (10.0 <= z_top <= 55.0 and 2000 <= feed <= 30000):
            return {"mode": "air_z_test", "ok": False, "error": "bounds: z_top[10,55] feed[2000,30000]"}
        with arm.task_lock:
            if arm.task_active:
                return {"mode": "air_z_test", "ok": False, "error": "task busy"}
            arm.task_active = True
            arm.task_abort = False
        try:
            cx, cy, cz = arm._t_pxyz()
            if not (150.0 <= cx <= 200.0 and -155.0 <= cy <= -105.0 and cz >= -1.0):
                return {"mode": "air_z_test", "ok": False, "error": "arm not in safe standby XY/Z box: (%.1f,%.1f,%.1f)" % (cx, cy, cz)}
            z_lo = 5.0
            if not (arm.ik_planar_ok(cx, cy, z_top)[0] and arm.ik_planar_ok(cx, cy, z_lo)[0]):
                return {"mode": "air_z_test", "ok": False, "error": "IK fail for z_low/z_top"}
            # Move to baseline z_lo=5 at fixed F3000, then timed lift to z_top at requested feed
            arm._g0_batch([(cx, cy, z_lo, 3000)], timeout=10.0, tag="air_z_lo")
            t0 = time.time()
            arm._g0_batch([(cx, cy, z_top, int(feed))], timeout=12.0, tag="air_z_hi")
            dt = time.time() - t0
            rx, ry, rz = arm._t_pxyz()
            err_mm = math.sqrt((rx - cx) ** 2 + (ry - cy) ** 2 + (rz - z_top) ** 2)
            print("%s AIR_Z_TEST z=(5->%.1f) F=%d dt=%.3fs err=%.2fmm" % (time.strftime("%H:%M:%S"), z_top, feed, dt, err_mm), flush=True)
            return {"mode": "air_z_test", "ok": True, "dt": round(dt, 3), "xyz": [round(rx, 2), round(ry, 2), round(rz, 2)],
                    "pos_err_mm": round(err_mm, 3), "z_top": z_top, "feed": feed}
        except Exception as e:
            return {"mode": "air_z_test", "ok": False, "error": str(e)[:120]}
        finally:
            with arm.task_lock:
                arm.task_active = False
                arm.base_hold = False
    m_sm = re.match(r"^SAFE_MOVE\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)\s+(\d+)$", s)
    if m_sm:
        x, y, z, feed = float(m_sm.group(1)), float(m_sm.group(2)), float(m_sm.group(3)), int(m_sm.group(4))
        if not (150.0 <= x <= 355.0 and -130.0 <= y <= 160.0 and 15.0 <= z <= 75.0):
            return {"mode": "safe_move", "ok": False, "error": "outside high-altitude box"}
        if not (400 <= feed <= 3000):
            return {"mode": "safe_move", "ok": False, "error": "feed out of range"}
        with arm.target_lock:
            if key not in arm.enabled_conns:
                return {"mode": "safe_move", "ok": False, "error": "ARM_OFF: not enabled"}
        with arm.task_lock:
            if arm.task_active:
                return {"mode": "safe_move", "ok": False, "error": "task busy"}
            arm.task_active = True
            arm.task_abort = False
        # DO NOT hold task_lock during motion (prevents task_lock <-> serial lock AB-BA deadlock)
        try:
            print("%s SAFE_MOVE_START X=%.1f Y=%.1f Z=%.1f" % (time.strftime("%H:%M:%S"), x, y, z), flush=True)
            ok_ik, why_ik = arm.ik_planar_ok(x, y, z)
            if not ok_ik:
                raise RuntimeError("unreachable: " + why_ik)
            arm._t_q("G90", 0.3)
            with arm.lock:
                arm._write_only("G0 X%.2f Y%.2f Z%.2f F%d" % (x, y, z, int(feed)))
            t_sm = time.time()
            done = False
            while time.time() - t_sm < 15.0:
                arm.touch(key)
                if arm.task_abort:
                    raise RuntimeError("__TASK_ABORT__")
                with arm.target_lock:
                    if key not in arm.enabled_conns:
                        raise RuntimeError("conn disabled")
                time.sleep(0.06)
                try:
                    cx, cy, cz = arm._t_pxyz()
                except Exception:
                    continue
                if math.sqrt((cx - x) ** 2 + (cy - y) ** 2 + (cz - z) ** 2) <= 1.5:
                    done = True
                    break
            if not done:
                raise RuntimeError("move timeout")
            time.sleep(0.35)
            arm.touch(key)
            try:
                rx, ry, rz = arm._t_pxyz()
            except Exception:
                rx, ry, rz = x, y, z
            arm._finish_motion_state()
            print("%s SAFE_MOVE_DONE X=%.1f Y=%.1f Z=%.1f" % (time.strftime("%H:%M:%S"), rx, ry, rz), flush=True)
            return {"mode": "safe_move", "ok": True,
                    "xyz": {"X": round(rx, 2), "Y": round(ry, 2), "Z": round(rz, 2)}}
        except Exception as e:
            return {"mode": "safe_move", "ok": False, "error": str(e)}
        finally:
            with arm.task_lock:
                arm.task_active = False
                arm.base_hold = False
    if s == "VISION_CHECK":
        dz = None
        if vision is not None and vision.ok:
            try:
                dz = vision.side_mouth_and_surface()
            except Exception as e:
                dz = {"err": str(e)}
        return {"mode": "vision_check", "vision_ok": (vision is not None and vision.ok),
                "side_gap": dz, "radar": (vision.radar_summary() if vision is not None else None)}
    m_pg = re.match(r"^PROBE_G0\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)$", s)
    if m_pg:
        # High-altitude boundary probe ONLY (Z 42..70mm, S 60..380mm) — far above all 10cm boxes.
        # Firmware checks IK before enqueuing G0, so unreachable probes return E22 and never move.
        px, py, pz = float(m_pg.group(1)), float(m_pg.group(2)), float(m_pg.group(3))
        ps = math.hypot(px, py)
        if not (-36.0 <= pz <= 70.0):
            return {"mode": "probe_g0", "ok": False, "error": "only Z in [-36,70] allowed"}
        if not (60.0 <= ps <= 375.0):
            return {"mode": "probe_g0", "ok": False, "error": "S in [60,375] required"}
        with arm.task_lock:
            if arm.task_active:
                return {"mode": "probe_g0", "ok": False, "error": "task busy"}
        with arm.target_lock:
            if key not in arm.enabled_conns:
                arm.enabled_conns.add(key)
                arm.conn_seen[key] = time.time()
        try:
            arm._t_q("G90", 0.4)
            time.sleep(0.1)
            cmd = "G0 X%.2f Y%.2f Z%.2f F800" % (px, py, pz)
            r = arm._t_q(cmd, 1.0)
            raw = r.get("raw", "")
            if raw == "":
                time.sleep(0.2)
                raw = arm._t_q(cmd, 1.0).get("raw", "")
            accepted = (raw != "") and ("unreachable" not in raw.lower()) and not raw.strip().upper().startswith("E")
            rx = ry = rz = None
            if accepted:
                # Wait until planner position reaches target AND stays settled for 8 consecutive polls (~1s)
                t0 = time.time()
                last = None
                stable = 0
                while time.time() - t0 < 14.0:
                    arm.touch(key)
                    time.sleep(0.12)
                    try:
                        cx, cy, cz = arm._t_pxyz()
                    except Exception:
                        continue
                    rx, ry, rz = cx, cy, cz
                    dist = math.sqrt((cx - px) ** 2 + (cy - py) ** 2 + (cz - pz) ** 2)
                    if dist <= 2.0 and last is not None:
                        step = math.sqrt((cx - last[0]) ** 2 + (cy - last[1]) ** 2 + (cz - last[2]) ** 2)
                        if step < 0.25:
                            stable += 1
                            if stable >= 8:
                                break
                        else:
                            stable = 0
                    else:
                        stable = 0
                    last = (cx, cy, cz)
                time.sleep(0.25)
                try:
                    rx, ry, rz = arm._t_pxyz()
                except Exception:
                    pass
                arm.touch(key)
            else:
                time.sleep(0.15)
                try:
                    rx, ry, rz = arm._t_pxyz()
                except Exception:
                    pass
            return {"mode": "probe_g0", "ok": accepted, "raw": raw, "target_s": round(ps, 2),
                    "s_real": round(math.hypot(rx, ry), 2) if rx is not None else None,
                    "xyz": {"X": round(rx, 2), "Y": round(ry, 2), "Z": round(rz, 2)} if rx is not None else None}
        except Exception as e:
            return {"mode": "probe_g0", "ok": False, "error": str(e)[:120]}
    if s == "PING":
        arm.touch(key)
        return None
    if s == "DRAG_END":
        arm.signal_drag_end()
        return {"mode": "drag_end"}
    m_sv = re.match(r"^SV_TUNE\s+(\d+)\s+(\d+(?:\.\d+)?)\s+(\d+(?:\.\d+)?)\s+(\d+(?:\.\d+)?)\s+(\d+(?:\.\d+)?)$", s)
    if m_sv:
        with arm.lock:
            arm.pump_engine = "servo"
            arm.sv_period = max(0.05, min(0.15, int(m_sv.group(1)) / 1000.0))
            arm.sv_kp = max(1.0, min(15.0, float(m_sv.group(2))))
            arm.sv_horizon = max(0.04, min(0.2, float(m_sv.group(3))))
            arm.sv_max_step = max(0.5, min(6.0, float(m_sv.group(4))))
            arm.sv_deadband = max(0.15, min(1.0, float(m_sv.group(5))))
            arm.last_p_send_ts = 0.0
        return {"mode": "sv_tune", "period_ms": int(arm.sv_period * 1000), "kp": arm.sv_kp,
                "horizon": arm.sv_horizon, "max_step": arm.sv_max_step, "deadband": arm.sv_deadband}
    m_tune = re.match(r"^P_TUNE\s+(\d+)\s+(\d+)\s+(\d+(?:\.\d+)?)\s+(\d+(?:\.\d+)?)$", s)
    if m_tune:
        with arm.lock:
            arm.pump_engine = "stream"
            arm.p_inflight_max = int(max(1, min(12, int(m_tune.group(1)))))
            arm.p_hz = float(max(10, min(80, int(m_tune.group(2)))))
            arm.p_max_step = float(max(0.3, min(4.0, float(m_tune.group(3)))))
            arm.p_lead_s = float(max(0.0, min(0.25, float(m_tune.group(4)))))
        return {"mode": "p_tune", "inflight": arm.p_inflight_max, "hz": arm.p_hz,
                "max_step": arm.p_max_step, "lead_s": arm.p_lead_s}
    if s == "ARM_ON":
        return {"mode": "arm_state", "enabled": arm.set_enabled(True, key)}
    if s == "ARM_OFF":
        return {"mode": "arm_state", "enabled": arm.set_enabled(False, key)}
    if s == "PUMP_ON":
        return arm.air_pump(True, key)
    if s == "PUMP_OFF":
        return arm.air_pump(False, key)
    if s == "REFRESH":
        return arm.telemetry(full=True) or {"mode": "refused", "error": "serial closed"}
    if s == "STATS":
        with arm.target_lock:
            target_R = arm.target_R
            enabled_n = len(arm.enabled_conns)
        with arm.cond:
            infl = arm.in_flight
        with arm.lock:
            return {"mode": "stats", "pump_count": arm.pump_count,
                    "planned_R": arm.planned_R, "target_R": target_R,
                    "in_flight": infl, "enabled_n": enabled_n,
                    "base_deg_s": arm.base_deg_s, "sw_period": arm.sw_period,
                    "S": arm.S, "last_error": arm.last_error}
    m = RSPEED_RE.match(s)
    if m:
        return arm.set_speed(float(m.group(1)))
    m = RTO_RE.match(s)
    if m:
        return arm.set_target(float(m.group(1)), key)
    m = MOVE_RE.match(s)
    if m:
        return arm.move(m.group(1), float(m.group(2)), key)
    m = POLAR_RE.match(s)
    if m:
        return arm.move_polar(m.group(1), float(m.group(2)), key)
    if s in ALLOW:
        return {"mode": "single", "item": arm.query(s, 0.6)}
    return {"mode": "refused", "error": "whitelist only", "cmd": s}


def main():
    clients = set()
    conn_guard = asyncio.Lock()
    seq = [0]
    close_timer = [None]
    force_full = [True]

    def ts():
        return time.strftime("%H:%M:%S")

    def cancel_close():
        if close_timer[0]:
            close_timer[0].cancel()
            close_timer[0] = None

    async def schedule_close():
        cancel_close()
        async def later():
            await asyncio.sleep(CLOSE_GRACE)
            async with conn_guard:
                if not clients:
                    await asyncio.to_thread(arm.close)
                    print("%s ARM_SERIAL_IDLE_CLOSED" % ts(), flush=True)
        close_timer[0] = asyncio.create_task(later())

    async def telemetry_loop():
        tick = [0]
        while True:
            task_run = bool(getattr(arm, "task_active", False))
            await asyncio.sleep(0.10 if task_run else TELEMETRY_INTERVAL)
            if not clients:
                continue
            tick[0] += 1
            full = force_full[0] or (not task_run and tick[0] % 30 == 1)   # ~9s full poll when idle
            force_full[0] = False
            def _collect_tel(f):
                d = arm.telemetry(f)
                if d:
                    d["task"] = arm.task_snapshot()
                return d
            try:
                data = await asyncio.to_thread(_collect_tel, full)
                if data:
                    text = json.dumps(data, ensure_ascii=False)
                    # Concurrent fan-out with per-client timeout so ONE stuck/frozen tab never delays healthy clients!
                    async def _send_one(c):
                        try:
                            await asyncio.wait_for(c.send(text), timeout=0.35)
                            return None
                        except Exception:
                            return c

                    res = await asyncio.gather(*[_send_one(c) for c in list(clients)])
                    dead = [c for c in res if c is not None]
                    if dead:
                        # Remove dead clients from broadcast set IMMEDIATELY; close asynchronously without blocking loop.
                        for dc in dead:
                            clients.discard(dc)

                        async def _close_quietly(dc):
                            try:
                                await asyncio.wait_for(dc.close(), timeout=0.4)
                            except Exception:
                                try:
                                    if getattr(dc, "transport", None) is not None:
                                        dc.transport.close()
                                except Exception:
                                    pass

                        for dc in dead:
                            asyncio.create_task(_close_quietly(dc))
            except Exception as e:
                print("%s TELEMETRY_ERR %s" % (ts(), e), flush=True)

    async def depth_boxes_broadcast_loop():
        """Forward freshly computed depth-box results from the dedicated worker thread to WS clients."""
        last_seq = [0]
        while True:
            try:
                seq = int(getattr(arm, "_db_seq", 0))
                cache = getattr(arm, "_db_cache", None)
                if seq != last_seq[0] and cache is not None and clients:
                    last_seq[0] = seq
                    text = json.dumps(cache, ensure_ascii=False)
                    async def _send_db(c):
                        try:
                            await asyncio.wait_for(c.send(text), timeout=0.25)
                            return None
                        except Exception:
                            return c
                    out = await asyncio.gather(*[_send_db(c) for c in list(clients)])
                    for dc in out:
                        if dc is not None:
                            clients.discard(dc)
            except Exception as e:
                print("%s DB_BCAST_ERR %s" % (ts(), str(e)[:120]), flush=True)
            await asyncio.sleep(0.015)

    async def handler(websocket):
        key = object()
        async with conn_guard:
            cancel_close()
            seq[0] += 1
            my_seq = seq[0]
            clients.add(websocket)
            force_full[0] = True
            if len(clients) == 1 and (arm.s is None or not arm.s.is_open):
                info = await asyncio.to_thread(arm.open)
            else:
                info = "shared"
        try:
            await websocket.send(json.dumps({"mode": "ready", "dev": arm.s.port if arm.s else DEV, "serial": info,
                                             "motion": "locked", "feed": MOVE_FEED,
                                             "seq": my_seq}))
            print("%s ARM_WEB_CLIENT_CONNECTED seq=%d clients=%d serial=%s"
                  % (ts(), my_seq, len(clients), info), flush=True)
            slow_q = asyncio.Queue()

            async def slow_worker():
                while True:
                    msg = await slow_q.get()
                    try:
                        resp = await asyncio.to_thread(handle_sync, msg, key)
                        if resp is not None:
                            await asyncio.wait_for(websocket.send(json.dumps(resp, ensure_ascii=False)), timeout=2.0)
                    except asyncio.CancelledError:
                        raise
                    except Exception as e:
                        try:
                            await websocket.send(json.dumps({"mode": "error", "error": str(e)}, ensure_ascii=False))
                        except Exception:
                            break

            sw = asyncio.create_task(slow_worker())
            try:
                async for message in websocket:
                    arm.touch(key)
                    s_fast = re.sub(r"\s+", " ", str(message).strip().upper())
                    if s_fast == "PING":
                        continue
                    if s_fast == "DRAG_END":
                        arm.signal_drag_end()
                        continue
                    if s_fast == "TASK_ABORT":
                        # atomic bool store: NEVER acquire threading.Lock on asyncio event loop thread
                        if arm.task_active:
                            print("%s TASK_ABORT_RECEIVED seq=%d" % (time.strftime("%H:%M:%S"), my_seq), flush=True)
                            arm.task_abort = True
                        try:
                            await asyncio.wait_for(websocket.send(json.dumps({"mode": "task_ack", "ok": True, "action": "abort"}, ensure_ascii=False)), timeout=0.3)
                        except Exception:
                            pass
                        continue
                    m_fast = RTO_RE.match(s_fast)
                    if m_fast:
                        try:
                            r_fast = arm.set_target(float(m_fast.group(1)), key)
                            await websocket.send(json.dumps(r_fast, ensure_ascii=False))
                        except Exception:
                            pass
                        continue
                    if s_fast == "ARM_OFF":
                        # await to_thread suspends coroutine WITHOUT blocking event loop, and preserves arm_state reply
                        en = await asyncio.to_thread(arm.set_enabled, False, key)
                        try:
                            await websocket.send(json.dumps({"mode": "arm_state", "enabled": bool(en)}, ensure_ascii=False))
                        except Exception:
                            break
                        continue
                    slow_q.put_nowait(message)
            finally:
                sw.cancel()
                try:
                    await sw
                except asyncio.CancelledError:
                    pass
                except Exception:
                    pass
        except ConnectionClosed:
            pass
        except Exception as e:
            print("%s ARM_WEB_CLIENT_ERR seq=%d %s" % (ts(), my_seq, e), flush=True)
        finally:
            async with conn_guard:
                clients.discard(websocket)
                with arm.target_lock:
                    arm.enabled_conns.discard(key)
                    arm.conn_seen.pop(key, None)
                    if not arm.enabled_conns:
                        arm.target_R = None
                if not clients:
                    await schedule_close()
                print("%s ARM_WEB_CLIENT_LEFT seq=%d clients=%d" % (ts(), my_seq, len(clients)), flush=True)

    async def run():
        print("%s ARM_WEB_READY port=%d dev=%s mode=STOP_AND_WAIT_G2202_N0"
              % (ts(), PORT, DEV), flush=True)
        threading.Thread(target=arm.pump_worker, name="arm-pump", daemon=True).start()
        threading.Thread(target=arm._db_compute_worker, name="depth-box-calc", daemon=True).start()
        threading.Thread(target=arm.liveness_worker, name="arm-liveness", daemon=True).start()
        asyncio.create_task(telemetry_loop())
        asyncio.create_task(depth_boxes_broadcast_loop())
        async with serve(handler, "0.0.0.0", PORT, max_size=1024):
            await asyncio.Future()

    # v1239: rclpy.init() (called by VisionAssist at import) overrides SIGTERM with rclpy's internal shutdown handler
    # which does NOT stop asyncio.run -> bridge ignored SIGTERM and was SIGKILLed after TimeoutStopSec=10s on every restart.
    # Restore clean SIGTERM exit so systemd stop/restart finishes in <1s via SystemExit -> finally arm.close() (pump V0 + serial close).
    import signal as _signal

    def _on_sigterm(signum, frame):
        print("%s SIGTERM_CLEAN_EXIT (close serial + pump V0)" % ts(), flush=True)
        raise SystemExit(0)

    _signal.signal(_signal.SIGTERM, _on_sigterm)
    try:
        asyncio.run(run())
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        try:
            arm.close()
        except Exception:
            pass
        # rclcpp C++ static destructors / non-joined executor threads abort() during interpreter teardown if left to GC.
        # Serial & pump V0 are already closed above -> exit immediately with clean status 0 for systemd.
        os._exit(0)


if __name__ == "__main__":
    main()
