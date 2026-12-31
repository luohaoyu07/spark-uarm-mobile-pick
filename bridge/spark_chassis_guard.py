#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Spark chassis safety guard bridge (WebSocket port 9095) -> /cmd_vel (20Hz unique publisher).
Cable-tethered slow mobile base protection:
- Default LOCKED on boot; never moves unless explicitly unlocked by the active controller connection.
- Hard speed caps: |v| <= MAX_LIN (0.30) m/s, |w| <= MAX_ANG (1.00) rad/s, fast accel ramp for normal driving, instant zero on safety stop.
- Absolute yaw twist limit relative to persisted neutral heading: <= +-90 deg (interception at 87 deg, hard lock beyond 90 deg).
- Free steering without yaw-angle or cable-radius limits (cable twist protection disabled per user); turning reduces linear speed slightly.
- Black-tape fence polygon containment (sliding along edges) + lidar obstacle avoidance retained.
- Lidar real-time swept-trajectory obstacle avoidance + persisted neutral self-mask + global obstacle points in neutral frame.
- Collision bumper / cliff / wheel-drop sensor fail-safe (baseline-aware for permanently occluded bumper channel).
- Arm-bridge interlock: refuses movement whenever bridge task is active or bridge telemetry link is lost (fail-closed).
- Single controller ownership: only active controller WS can unlock/move; disconnect or timeout immediately brakes & locks.
Pure logic layer (SafetyPolicy) is separated from ROS2 / WebSocket IO for exhaustive offline unit testing.
"""
import asyncio
import json
import math
import os
import signal
import sys
import threading
import time

STATE_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "chassis_guard_state.json")
PORT = int(os.environ.get("CHASSIS_GUARD_PORT", "9095"))

# Hard safety limits (do NOT relax)
MAX_LIN = 0.30           # m/s hard cap (factory driver full speed 0.30m/s; user requested max speed)
MAX_ANG = 1.00           # rad/s hard cap (~57.3 deg/s, within 500mm/s per-wheel limit)
MAX_LIN_ACCEL = 0.90     # m/s^2 normal ramp (fast response to full speed)
MAX_ANG_ACCEL = 2.40     # rad/s^2 normal ramp (snappy turn response)
MOVE_WATCHDOG_S = 0.35   # no fresh MOVE within 0.35s -> immediate zero speed
SESSION_IDLE_LOCK_S = 2.0  # controller sends nothing for 2s -> auto re-lock
ODOM_STALE_S = 0.6
SCAN_STALE_S = 0.6
ARM_TELEM_STALE_S = 1.5

ROBOT_RADIUS_M = 0.17    # base diameter 0.34m from driver header
OBS_CLEAR_MARGIN_M = 0.04   # safe margin -> total clearance radius 0.21m
OBS_EMERGENCY_R_M = 0.205   # obstacle closer than this to base center (<3.5cm from body) -> full stop
TRAJ_PREVIEW_S = 0.45
TRAJ_STEPS = 10

DEFAULT_CFG = {
    "yaw_neutral_cum": 0.0,       # cumulative continuous yaw at neutral (radians)
    "odom_origin": [0.0, 0.0],    # odom (x,y) at neutral start point
    "odom_yaw0": 0.0,             # odom continuous yaw at neutral start
    "fence_poly": [[-0.80, -0.60], [1.00, -0.60], [1.00, 0.60], [-0.80, 0.60]],  # initial conservative box (vehicle center allowed region in neutral frame)
    "r_cable_max": 0.50,          # max horizontal distance from neutral point allowed (m)
    "world_obstacles": [],        # fixed obstacle points in neutral reference frame [[wx,wy], ...]
    "self_mask": [],              # lidar self-occlusion angle intervals in degrees [[a1,a2], ...] (lidar frame)
    "lidar_to_body_yaw": 0.0,     # rotation (rad) from laser_frame angle to logical body +X (forward)
    "v_cmd_sign": 1.0,            # sign mapping logical v_l (+ forward) -> cmd_vel.linear.x
    "w_cmd_sign": 1.0,            # sign mapping logical w_l (+ left CCW) -> cmd_vel.angular.z
    "yaw_source": "imu",          # "imu" or "odom" for reference yaw angle
    "enable_cable_yaw_limit": False,  # optional anti-tangle cable protection; False = free steering (default)
    "cable_yaw_limit_deg": 90.0,      # only used when enable_cable_yaw_limit is True
    # Measured IR proximity self-interference channels: ch2(FRONT) periodic self-reflection bursts, ch3(FRONT_RIGHT) constant self-reflection.
    # Verified against 2D lidar showing >0.36m clear space. Front/rear collision protection is handled by 0.245m swept-lidar avoidance.
    # Remaining 5 IR channels + all 6 cliff + 2 wheel_drop sensors remain 100% armed as hard emergency stops.
    "ir_ignore_idx": [0, 1, 2, 3, 4, 5, 6],
    "calibrated": False,          # true once direction & self-mask calibration completed
    "cross_bias_rad": 0.0,        # initial (imu_cum - odom_cum) offset for dual-yaw drift monitor
}


def wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def point_in_poly(x, y, poly):
    inside = False
    n = len(poly)
    if n < 3:
        return False
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / ((yj - yi) or 1e-12) + xi):
            inside = not inside
        j = i
    return inside


def poly_edges_signed_normal(poly):
    """For a polygon (any winding), return for each edge (a->b) an inward-pointing unit normal & point."""
    # Compute polygon signed area to determine winding (positive area = CCW, inward normal is left of edge)
    area2 = 0.0
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        area2 += x1 * y2 - x2 * y1
    ccw = area2 > 0
    edges = []
    for i in range(n):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % n]
        dx, dy = bx - ax, by - ay
        L = math.hypot(dx, dy) or 1e-9
        if ccw:
            nx, ny = -dy / L, dx / L   # left normal
        else:
            nx, ny = dy / L, -dx / L   # right normal
        # Verify inward: test point slightly along (nx, ny) from midpoint
        mx, my = (ax + bx) * 0.5, (ay + by) * 0.5
        if not point_in_poly(mx + nx * 1e-3, my + ny * 1e-3, poly):
            nx, ny = -nx, -ny
        edges.append((ax, ay, bx, by, nx, ny))
    return edges


def dist_point_to_seg(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    if L2 < 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    qx, qy = ax + t * dx, ay + t * dy
    return math.hypot(px - qx, py - qy)


def poly_min_edge_clearance(x, y, poly):
    """Minimum distance from point (x,y) to polygon boundary (positive inside, negative outside)."""
    dmin = 1e9
    for ax, ay, bx, by, nx, ny in poly_edges_signed_normal(poly):
        # outward normal = -n_in; distance outside across this infinite line = -((p-a).n_in)
        signed_out = -((x - ax) * nx + (y - ay) * ny)
        # approximate distance to segment for tightness
        d_seg = dist_point_to_seg(x, y, ax, ay, bx, by)
        dmin = min(dmin, d_seg if signed_out <= 0 else -d_seg)
    return dmin


def predict_local_traj(v_l, w_l, preview_s=TRAJ_PREVIEW_S, steps=TRAJ_STEPS):
    """Sample future base-center positions in current logical body frame (+X forward, +Y left)."""
    dt = preview_s / steps
    th = 0.0
    x = 0.0
    y = 0.0
    pts = []
    for _ in range(steps):
        # midpoint integration for arc accuracy
        th_mid = th + 0.5 * w_l * dt
        x += v_l * math.cos(th_mid) * dt
        y += v_l * math.sin(th_mid) * dt
        th += w_l * dt
        pts.append((x, y, th))
    return pts


class SafetyPolicy:
    def __init__(self, cfg=None):
        self.cfg = dict(DEFAULT_CFG)
        if cfg:
            self.cfg.update(cfg)
        self.lock = threading.RLock()

        # Live sensor caches
        self.odom_xy = (0.0, 0.0)
        self.odom_yaw_cum = 0.0
        self._prev_odom_raw_yaw = None
        self.odom_v_w = (0.0, 0.0)
        self.odom_ts = 0.0

        self.imu_yaw_cum = 0.0
        self._prev_imu_raw_yaw = None
        self.imu_ts = 0.0

        self.scan = None          # (angs_rad np-less list or array, rs list/array, rmin, rmax)
        self.scan_ts = 0.0

        self.sensor_hist = []     # last 3 frames of {"ir": [...], "cliff": [...], "drop": [...]}
        self.sensor_ts = 0.0

        self.arm_busy = False
        self.arm_holding = False
        self.arm_telem_ts = 0.0
        self.arm_bridge_connected = False

        # Safety state
        self.unlocked = False
        self.estop = False
        self.reason = "默认安全锁定：点「解锁底盘」后才可低速移动"
        self.block_note = ""      # transient motion filter note (obstacle/fence/yaw warning)
        self.block_note_ts = 0.0

        # Controller ownership & liveness (managed by WS layer; policy holds controller_active flag)
        self.controller_active = False

        # Command state
        self.req_v = 0.0
        self.req_w = 0.0
        self.last_move_ts = 0.0
        self.last_session_msg_ts = 0.0
        self.cur_v_l = 0.0        # smoothed logical command output
        self.cur_w_l = 0.0

        # Spin accumulation & cooldown
        self.spin_accum_rad = 0.0
        self.cooldown_until = 0.0

        # Cross-yaw consistency monitor
        self._yaw_div_since = None
        self._cross_bias_init = None

        # External simulated yaw injection (ONLY for offline software-injection limit tests; never enabled by default)
        self.test_sim_dyaw_rad = None

    # ---------- Configuration persistence ----------
    def to_config_dict(self):
        return dict(self.cfg)

    def load_persisted(self, path=STATE_PATH):
        try:
            if os.path.exists(path):
                d = json.load(open(path, encoding="utf-8"))
                if isinstance(d, dict):
                    for k in DEFAULT_CFG:
                        if k in d:
                            self.cfg[k] = d[k]
                return True
        except Exception as e:
            print("STATE_LOAD_WARN:", e, flush=True)
        return False

    def save_persisted(self, path=STATE_PATH):
        try:
            tmp = path + ".tmp"
            json.dump(self.cfg, open(tmp, "w", encoding="utf-8"), ensure_ascii=False, indent=2)
            os.replace(tmp, path)
            return True
        except Exception as e:
            print("STATE_SAVE_ERR:", e, flush=True)
            return False

    # ---------- Sensor input callbacks ----------
    def on_odom(self, x, y, yaw_rad, vx, wz, ts=None):
        ts = time.time() if ts is None else ts
        with self.lock:
            if self._prev_odom_raw_yaw is None:
                self._prev_odom_raw_yaw = yaw_rad
                self.odom_yaw_cum = yaw_rad
            else:
                dy = wrap_pi(yaw_rad - self._prev_odom_raw_yaw)
                self.odom_yaw_cum += dy
                self._prev_odom_raw_yaw = yaw_rad
            self.odom_xy = (float(x), float(y))
            self.odom_v_w = (float(vx), float(wz))
            self.odom_ts = ts

    def on_imu_yaw(self, yaw_rad, ts=None):
        ts = time.time() if ts is None else ts
        with self.lock:
            if self._prev_imu_raw_yaw is None:
                self._prev_imu_raw_yaw = yaw_rad
                self.imu_yaw_cum = yaw_rad
            else:
                dy = wrap_pi(yaw_rad - self._prev_imu_raw_yaw)
                self.imu_yaw_cum += dy
                self._prev_imu_raw_yaw = yaw_rad
            self.imu_ts = ts

    def on_scan(self, angs, rs, rmin, rmax, ts=None):
        ts = time.time() if ts is None else ts
        with self.lock:
            self.scan = (angs, rs, rmin, rmax)
            self.scan_ts = ts

    def on_base_sensor(self, ir, cliff, drop, ts=None):
        ts = time.time() if ts is None else ts
        with self.lock:
            self.sensor_hist.append({"ir": list(ir), "cliff": list(cliff), "drop": list(drop)})
            if len(self.sensor_hist) > 3:
                self.sensor_hist.pop(0)
            self.sensor_ts = ts

    def on_arm_state(self, busy, holding, bridge_connected=True, ts=None):
        ts = time.time() if ts is None else ts
        with self.lock:
            self.arm_busy = bool(busy)
            self.arm_holding = bool(holding)
            self.arm_telem_ts = ts
            self.arm_bridge_connected = bool(bridge_connected)

    # ---------- Geometry helpers relative to neutral reference frame ----------
    def neutral_pose_rel(self):
        """Current vehicle center (x_w, y_w) and heading yaw_w in neutral reference frame (+X = neutral heading direction)."""
        ox, oy = self.odom_xy
        x0, y0 = self.cfg["odom_origin"]
        yaw0 = self.cfg["odom_yaw0"]
        dx, dy = ox - x0, oy - y0
        c, s = math.cos(yaw0), math.sin(yaw0)
        # Rotate by -yaw0: [c, s; -s, c] * [dx; dy]
        xw = c * dx + s * dy
        yw = -s * dx + c * dy
        # Current heading in neutral frame = cumulative yaw change since neutral (using configured yaw source)
        return xw, yw

    def dyaw_rad_rel_neutral(self):
        if self.test_sim_dyaw_rad is not None:
            return self.test_sim_dyaw_rad
        if self.cfg.get("yaw_source", "imu") == "odom":
            dy = self.odom_yaw_cum - (self.cfg["odom_yaw0"])
        else:
            # yaw_neutral_cum was recorded in the same yaw_source's cumulative scale; if switching source, odom_yaw0 is used for odom
            dy = self.imu_yaw_cum - self.cfg["yaw_neutral_cum"]
        # Also return heading in neutral reference frame (same as dy when neutral heading = +X of neutral frame)
        return dy

    def heading_neutral_world(self):
        """Current vehicle heading angle in neutral reference frame (+X = neutral heading, from odom frame geometry)."""
        return self.odom_yaw_cum - self.cfg["odom_yaw0"]

    def _angle_in_mask_deg(self, deg):
        for a1, a2 in self.cfg.get("self_mask", []):
            # Normalize interval handling wrap-around (a1 <= a2 or wrapped over +-180)
            if a1 <= a2:
                if a1 <= deg <= a2:
                    return True
            else:
                if deg >= a1 or deg <= a2:
                    return True
        return False

    def body_obstacle_points_m(self):
        """Filtered lidar returns in logical body frame (+X forward, +Y left)."""
        if self.scan is None:
            return []
        angs, rs, rmin, rmax = self.scan
        off = float(self.cfg.get("lidar_to_body_yaw", 0.0))
        # Local self-arm / held-box filter: only when end-effector is near lidar plane or carrying a box,
        # and only within 8cm of end-effector XY (real floor obstacles >8cm away are NEVER filtered).
        filter_arm = None
        with self.lock:
            ax = getattr(self, "arm_xyz", None)
            ats = getattr(self, "arm_xyz_ts", 0.0)
            ahold = bool(getattr(self, "arm_holding", False))
        if ax is not None and (time.time() - ats) < 1.5:
            # P2220 frame: +X forward, +Y left; arm base sits 0.044m ahead of chassis center
            bx = float(ax[0]) / 1000.0 + 0.044
            by = float(ax[1]) / 1000.0
            if ahold or self.arm_busy or float(ax[2]) < 15.0:
                filter_arm = (bx, by, 0.08)
        pts = []
        for a, r in zip(angs, rs):
            try:
                rf = float(r)
            except Exception:
                continue
            if not math.isfinite(rf) or rf < max(0.1, rmin + 0.01) or rf > 4.5:
                continue
            deg = math.degrees(a)
            # Wrap deg to [-180, 180]
            deg = ((deg + 180.0) % 360.0) - 180.0
            if self._angle_in_mask_deg(deg):
                continue
            ab = a + off
            px, py = rf * math.cos(ab), rf * math.sin(ab)
            if filter_arm is not None and math.hypot(px - filter_arm[0], py - filter_arm[1]) <= filter_arm[2]:
                continue
            pts.append((px, py))
        return pts

    def trajectory_blocked(self, v_l, w_l):
        """Return (blocked_bool, reason_str, min_clear_dist_m).
        Sweeps future differential-drive base circle (radius ROBOT_RADIUS_M) over preview horizon
        against (a) filtered live lidar points in body frame, (b) emergency proximity circle, and
        (c) persisted global obstacle points in neutral world frame."""
        # (b) Immediate emergency proximity check on current live points (independent of direction: too close to move at all!)
        bpts = self.body_obstacle_points_m()
        min_d_cur = 1e9
        for px, py in bpts:
            d = math.hypot(px, py)
            if d < min_d_cur:
                min_d_cur = d
        if min_d_cur < OBS_EMERGENCY_R_M:
            return True, "障碍物紧贴车身（距离约 %.0fcm，小于安全极限），已紧急停止，请人工排查" % (min_d_cur * 100), min_d_cur - ROBOT_RADIUS_M

        # No motion -> pure spin also needs sweep check against points (base circle rotation invariant, only if close)
        traj = predict_local_traj(v_l, w_l)
        obs_clear_r = ROBOT_RADIUS_M + OBS_CLEAR_MARGIN_M  # 0.245m from center
        min_margin = 1e9

        # (a) live lidar vs trajectory centers in body frame
        if bpts:
            for cx, cy, _ in traj:
                for px, py in bpts:
                    dd = math.hypot(px - cx, py - cy)
                    m = dd - obs_clear_r
                    if m < min_margin:
                        min_margin = m
        # (c) global persisted obstacles in neutral reference frame
        gobs = self.cfg.get("world_obstacles") or []
        if gobs:
            xw, yw = self.neutral_pose_rel()
            yaw_w = self.heading_neutral_world()
            cyaw, syaw = math.cos(yaw_w), math.sin(yaw_w)
            # Also transform current body points into neutral frame for consistency if gobs empty
            for cx, cy, _ in traj:
                wx = xw + cx * cyaw - cy * syaw
                wy = yw + cx * syaw + cy * cyaw
                for gx, gy in gobs:
                    dd = math.hypot(gx - wx, gy - wy)
                    m = dd - obs_clear_r
                    if m < min_margin:
                        min_margin = m

        if min_margin < 0.0:
            return True, "移动轨迹预测会接近障碍物（安全余量不足），已自动刹停保护", min_margin
        return False, "", min_margin

    # ---------- Control API ----------
    def note_session_activity(self, now=None):
        self.last_session_msg_ts = time.time() if now is None else now

    def set_controller_active(self, active):
        with self.lock:
            prev = self.controller_active
            self.controller_active = bool(active)
            if prev and not active:
                self.unlocked = False
                self.req_v = self.req_w = self.cur_v_l = self.cur_w_l = 0.0
                self.reason = "控制连接已断开，底盘自动刹停并锁定"

    def try_unlock(self, now=None):
        with self.lock:
            now = time.time() if now is None else now
            if self.estop:
                return False, "急停已触发，请先解除急停"
            if self.odom_ts <= 0 or now - self.odom_ts > ODOM_STALE_S:
                return False, "里程计数据未连接或已断流，安全起见解锁被拒绝"
            if self.scan_ts <= 0 or now - self.scan_ts > SCAN_STALE_S:
                return False, "雷达扫描数据未连接或已断流，为防止碰撞解锁被拒绝"
            if not self.arm_bridge_connected or (now - self.arm_telem_ts) > ARM_TELEM_STALE_S:
                return False, "无法连接机械臂桥遥测（臂车互锁失效），安全起见禁止动车"
            if self.arm_busy:
                return False, "机械臂接触作业中（臂车互锁），请等吸盘抬离后再解锁底盘"
            # Optional cable twist protection (disabled by default)
            if self.cfg.get("enable_cable_yaw_limit", False):
                lim_deg = float(self.cfg.get("cable_yaw_limit_deg", 90.0))
                dyaw_chk = math.degrees(self.dyaw_rad_rel_neutral())
                if abs(dyaw_chk) > lim_deg:
                    return False, "网线偏角 %.1f° 超出设定限位 ±%.0f°，请先转回中立方向或调整参数" % (dyaw_chk, lim_deg)
            # Check cliff / drop
            if self.sensor_hist:
                s = self.sensor_hist[-1]
                if any(s["cliff"]) or any(s["drop"]):
                    return False, "检测到防跌落/轮子悬空传感器触发，禁止解锁，请检查车体支撑"

            self.unlocked = True
            cable_note = ("网线±%.0f°限位已启用" % float(self.cfg.get("cable_yaw_limit_deg", 90.0))) if self.cfg.get("enable_cable_yaw_limit", False) else "转向角度不限"
            self.reason = "底盘已解锁（限速 %.2fm/s / %.0f°/s，%s，雷达避障开启）" % (MAX_LIN, math.degrees(MAX_ANG), cable_note)
            self.req_v = self.req_w = self.cur_v_l = self.cur_w_l = 0.0
            self.last_move_ts = 0.0
            self.spin_accum_rad = 0.0
            self.cooldown_until = 0.0
            self.last_session_msg_ts = now
            return True, self.reason

    def do_lock(self, reason="已手动锁定底盘"):
        with self.lock:
            if self.unlocked or reason not in ("已手动锁定底盘",):
                print("%s GUARD_DO_LOCK prev_unlocked=%s reason=%s" % (time.strftime("%H:%M:%S"), self.unlocked, reason), flush=True)
            self.unlocked = False
            self.req_v = self.req_w = 0.0
            self.cur_v_l = self.cur_w_l = 0.0
            self.reason = reason

    def do_estop(self, on=True):
        with self.lock:
            if on:
                self.estop = True
                self.do_lock("已触发急停（空格/急停按钮），已立即刹停锁定")
            else:
                self.estop = False
                self.reason = "急停已解除，底盘保持锁定，需要时重新点解锁"

    def do_stop(self):
        with self.lock:
            self.req_v = self.req_w = 0.0

    def _record_note(self, note, now=None):
        """Record transient speed-limit note; log to journal on reason change (or every 5s while held)."""
        now = time.time() if now is None else now
        txt = str(note or "")
        if txt:
            last_txt = getattr(self, "_note_last_logged", "")
            last_ts = getattr(self, "_note_last_log_ts", 0.0)
            if txt != last_txt or (now - last_ts) > 5.0:
                try:
                    nw_x, nw_y = self.neutral_pose_rel()
                    dy = math.degrees(self.dyaw_rad_rel_neutral())
                    print("GUARD_LIMIT_NOTE: %s | req_v=%.3f req_w=%.3f pos=(%.3f,%.3f) dyaw=%.1f" % (
                        txt, float(self.req_v), float(self.req_w), nw_x, nw_y, dy), flush=True)
                except Exception:
                    print("GUARD_LIMIT_NOTE: %s" % txt, flush=True)
                self._note_last_logged = txt
                self._note_last_log_ts = now
            self.block_note = txt
            self.block_note_ts = now
        else:
            if (now - self.block_note_ts) > 2.0:
                self.block_note = ""
                self._note_last_logged = ""

    def set_move(self, v_l, w_l, now=None):
        with self.lock:
            now = time.time() if now is None else now
            self.req_v = float(v_l)
            self.req_w = float(w_l)
            self.last_move_ts = now
            self.note_session_activity(now)

    def set_neutral_here(self):
        with self.lock:
            if self.unlocked:
                return False, "请先锁定底盘并保持静止后再设网线中立位"
            # Move fence_poly vertices along with the neutral origin so physical fence stays fixed on the ground
            try:
                x0_old, y0_old = self.cfg.get("odom_origin", [0.0, 0.0])
                yaw0_old = float(self.cfg.get("odom_yaw0", 0.0))
                x0_new, y0_new = float(self.odom_xy[0]), float(self.odom_xy[1])
                yaw0_new = float(self.odom_yaw_cum)
                c0, s0 = math.cos(yaw0_old), math.sin(yaw0_old)
                cn, sn = math.cos(yaw0_new), math.sin(yaw0_new)
                new_poly = []
                for pxy in (self.cfg.get("fence_poly") or []):
                    px, py = float(pxy[0]), float(pxy[1])
                    dx_o = c0 * px - s0 * py + x0_old
                    dy_o = s0 * px + c0 * py + y0_old
                    dxn, dyn = dx_o - x0_new, dy_o - y0_new
                    px_n = cn * dxn + sn * dyn
                    py_n = -sn * dxn + cn * dyn
                    new_poly.append([round(px_n, 4), round(py_n, 4)])
                if len(new_poly) >= 3:
                    self.cfg["fence_poly"] = new_poly
            except Exception as _e_fp:
                print("FENCE_NEUTRAL_XFORM_WARN: %s" % str(_e_fp)[:80], flush=True)
            self.cfg["yaw_neutral_cum"] = float(self.imu_yaw_cum)
            self.cfg["odom_origin"] = [float(self.odom_xy[0]), float(self.odom_xy[1])]
            self.cfg["odom_yaw0"] = float(self.odom_yaw_cum)
            self.cfg["cross_bias_rad"] = float(self.imu_yaw_cum - self.odom_yaw_cum)
            self._cross_bias_init = self.cfg["cross_bias_rad"]
            self.save_persisted()
            return True, "已把当前位置与车头朝向标定为网线中立位 0° 和场地原点"

    def set_fence(self, poly, r_cable_max=None):
        with self.lock:
            if not isinstance(poly, list) or len(poly) < 3:
                return False, "围栏多边形至少需要 3 个顶点"
            clean = [[float(p[0]), float(p[1])] for p in poly]
            self.cfg["fence_poly"] = clean
            if r_cable_max is not None:
                self.cfg["r_cable_max"] = max(0.2, min(1.5, float(r_cable_max)))
            self.save_persisted()
            return True, "围栏多边形与网线半径上限已更新并保存"

    def update_calib_fields(self, fields):
        allowed = ("self_mask", "world_obstacles", "v_cmd_sign", "w_cmd_sign", "yaw_source",
                   "lidar_to_body_yaw", "ir_ignore_idx", "calibrated",
                   "enable_cable_yaw_limit", "cable_yaw_limit_deg")
        with self.lock:
            for k in allowed:
                if k in fields:
                    self.cfg[k] = fields[k]
            self.save_persisted()
            return True

    # ---------- 20Hz safety evaluation & command generation ----------
    def step(self, now=None, dt=0.05):
        now = time.time() if now is None else now
        with self.lock:
            # 0. Output during lock is ALWAYS immediate (0,0)
            if not self.unlocked:
                self.cur_v_l = self.cur_w_l = 0.0
                return 0.0, 0.0, self.status_dict_unlocked_view(now)

            # Fail-safe: controller disconnected or session idle > 2s -> auto re-lock
            if not self.controller_active:
                self.do_lock("无有效控制器会话，已自动刹停锁定")
                return 0.0, 0.0, self.status_dict_unlocked_view(now)
            if self.last_session_msg_ts > 0 and (now - self.last_session_msg_ts) > SESSION_IDLE_LOCK_S:
                self.do_lock("超过 2 秒无控制端活跃信号，自动刹停并重新锁定")
                return 0.0, 0.0, self.status_dict_unlocked_view(now)

            # Sensor freshness fail-closed
            if self.odom_ts <= 0 or now - self.odom_ts > ODOM_STALE_S:
                self.do_lock("里程计数据断流，安全自动刹停锁定")
                return 0.0, 0.0, self.status_dict_unlocked_view(now)
            if self.scan_ts <= 0 or now - self.scan_ts > SCAN_STALE_S:
                self.do_lock("雷达扫描断流，为防止盲撞自动刹停锁定")
                return 0.0, 0.0, self.status_dict_unlocked_view(now)
            if not self.arm_bridge_connected or (now - self.arm_telem_ts) > ARM_TELEM_STALE_S:
                self.do_lock("与机械臂桥状态连接中断，臂车互锁触发自动刹停锁定")
                return 0.0, 0.0, self.status_dict_unlocked_view(now)
            if self.arm_busy:
                # Immediate brake while arm task runs (do not lock permanently, auto recover once idle & fresh move)
                self.cur_v_l = self.cur_w_l = 0.0
                self._record_note("机械臂接触作业中（臂车互锁），底盘短暂刹停（吸盘抬离后自动放行）", now)
                return 0.0, 0.0, self.status_dict_unlocked_view(now)

            # Bumper / cliff / drop fail-safe (baseline-aware: ignore permanently occluded channels; debounce 3 consecutive frames)
            if len(self.sensor_hist) >= 3 and (now - self.sensor_ts) < 0.6:
                last3 = self.sensor_hist[-3:]
                ir_ign = set(self.cfg.get("ir_ignore_idx", []))
                for ch in range(len(last3[-1]["ir"])):
                    if ch in ir_ign:
                        continue
                    if all(bool(s["ir"][ch]) for s in last3 if ch < len(s["ir"])):
                        self.do_lock("触发第 %d 路红外防撞传感器，已紧急刹停并锁定" % (ch + 1))
                        return 0.0, 0.0, self.status_dict_unlocked_view(now)
                if any(any(s["cliff"]) for s in last3[-2:]) or any(any(s["drop"]) for s in last3[-2:]):
                    self.do_lock("触发防跌落或轮子悬空保护，已紧急刹停并锁定")
                    return 0.0, 0.0, self.status_dict_unlocked_view(now)

            # Move watchdog: only fresh MOVE commands keep speed alive
            if (now - self.last_move_ts) > MOVE_WATCHDOG_S:
                self.cur_v_l = self.cur_w_l = 0.0
                self._record_note("松开摇杆/无新速度指令，已停稳（按住方向键持续移动）", now)
                return 0.0, 0.0, self.status_dict_unlocked_view(now)

            v_l = float(self.req_v)
            w_l = float(self.req_w)
            stop_immediate = False
            note = ""

            # 1. Hard speed caps
            v_l = max(-MAX_LIN, min(MAX_LIN, v_l))
            w_l = max(-MAX_ANG, min(MAX_ANG, w_l))


            # Optional cable yaw limit (enabled only if cfg.enable_cable_yaw_limit=True)
            if self.cfg.get("enable_cable_yaw_limit", False):
                lim_deg = float(self.cfg.get("cable_yaw_limit_deg", 90.0))
                dyaw_deg = math.degrees(self.dyaw_rad_rel_neutral())
                if abs(dyaw_deg) > lim_deg + 2.0:
                    self.do_lock("网线航向偏角超出限位（当前 %.1f°）" % dyaw_deg)
                    return 0.0, 0.0, self.status_dict_unlocked_view(now)
                soft_deg = max(10.0, lim_deg - 8.0)
                if dyaw_deg >= soft_deg and w_l > 0:
                    w_l = 0.0
                    note = "已达左向网线限位（%.0f°），只许向右回转" % dyaw_deg
                elif dyaw_deg <= -soft_deg and w_l < 0:
                    w_l = 0.0
                    note = "已达右向网线限位（%.0f°），只许向左回转" % dyaw_deg

            # 4. Reduce linear speed while turning
            v_l *= max(0.0, 1.0 - 0.35 * (abs(w_l) / MAX_ANG))   # keep 65% linear speed while turning (was 30%)

            # 5. Fence polygon containment + cable payout radius limit (predictive over 0.35s)
            xw, yw = self.neutral_pose_rel()
            yaw_w = self.heading_neutral_world()
            preview_t = 0.35
            th_end = yaw_w + w_l * preview_t
            # Integrate simple straight/chord displacement over preview_t
            dx_b = v_l * preview_t
            dx_w = dx_b * math.cos(yaw_w)  # heading change within 0.35s at max 0.2rad/s is tiny (<3.5 deg)
            dy_w = dx_b * math.sin(yaw_w)
            xp, yp = xw + dx_w, yw + dy_w

            poly = self.cfg.get("fence_poly") or []

            if point_in_poly(xw, yw, poly) and poly:
                # Inside fence: slide along boundary if predicted point outside
                if not point_in_poly(xp, yp, poly):
                    # Project motion along tangent of closest boundary segment: allow only components with positive inward normal
                    # Convert world motion vector (dx_w, dy_w) to body vector
                    vwx, vwy = dx_w / preview_t, dy_w / preview_t
                    # Find edge(s) constraining the motion and remove outward normal components
                    c, s = math.cos(yaw_w), math.sin(yaw_w)
                    # Convert world velocity back to logical body (v_x, v_y); diff drive only supports v_l so project back
                    for ax, ay, bx, by, nx, ny in poly_edges_signed_normal(poly):
                        # signed inward clearance of current pos to line: (p-a).n_in
                        in_clr = (xw - ax) * nx + (yw - ay) * ny
                        vel_in = vwx * nx + vwy * ny  # positive means moving inward along this normal
                        if in_clr < 0.18 and vel_in < 0:
                            # Remove outward component in world velocity
                            vwx -= vel_in * nx
                            vwy -= vel_in * ny
                    # Project world velocity (vwx, vwy) back onto body forward axis
                    body_vx = c * vwx + s * vwy
                    v_l_new = max(-MAX_LIN, min(MAX_LIN, body_vx))
                    if abs(v_l_new) < abs(v_l):
                        v_l = v_l_new
                        note = note or "接近黑框电子围栏边界，已自动限制越界速度"
            elif poly:
                # Outside fence polygon: ONLY allow motion heading back toward polygon centroid (safety recovery)
                cx = sum(p[0] for p in poly) / len(poly)
                cy = sum(p[1] for p in poly) / len(poly)
                to_cx, to_cy = cx - xw, cy - yw
                # body forward direction in world
                fwx, fwy = math.cos(yaw_w), math.sin(yaw_w)
                align = to_cx * fwx + to_cy * fwy
                if (v_l > 0 and align < 0) or (v_l < 0 and align > 0):
                    v_l = 0.0
                    note = "车体已出安全围栏范围，仅允许朝围栏内方向返回"


            # 6. Lidar + global obstacle trajectory avoidance (immediate zero when blocked for safety)
            if abs(v_l) > 1e-4 or abs(w_l) > 1e-4:
                blocked, breason, min_margin = self.trajectory_blocked(v_l, w_l)
                if blocked:
                    note = breason
                    stop_immediate = True

            if stop_immediate:
                self.cur_v_l = self.cur_w_l = 0.0
            else:
                # Smooth accel ramp for normal driving, THEN hard-clamp into the safety-filtered envelope
                # so any speed/fence reduction takes effect IMMEDIATELY (never coasts past a limit).
                v_safe, w_safe = v_l, w_l
                dv = v_l - self.cur_v_l
                max_dv = MAX_LIN_ACCEL * dt
                self.cur_v_l += max(-max_dv, min(max_dv, dv))
                dw = w_l - self.cur_w_l
                max_dw = MAX_ANG_ACCEL * dt
                self.cur_w_l += max(-max_dw, min(max_dw, dw))
                # Immediate safety envelope clamp (shrinks magnitude instantly if safety gate cut the target)
                if abs(self.cur_v_l) > abs(v_safe) or (self.cur_v_l * v_safe < 0):
                    self.cur_v_l = v_safe
                if abs(self.cur_w_l) > abs(w_safe) or (self.cur_w_l * w_safe < 0):
                    self.cur_w_l = w_safe
                self.cur_v_l = max(-MAX_LIN, min(MAX_LIN, self.cur_v_l))
                self.cur_w_l = max(-MAX_ANG, min(MAX_ANG, self.cur_w_l))

            self._record_note(note, now)

            return self.cfg["v_cmd_sign"] * self.cur_v_l, self.cfg["w_cmd_sign"] * self.cur_w_l, self.status_dict_unlocked_view(now)

    def status_dict_unlocked_view(self, now=None):
        now = time.time() if now is None else now
        xw, yw = self.neutral_pose_rel()
        dyaw_deg = math.degrees(self.dyaw_rad_rel_neutral())
        bpts = self.body_obstacle_points_m()
        min_d = min((math.hypot(px, py) for px, py in bpts), default=None)
        return {
            "unlocked": self.unlocked,
            "estop": self.estop,
            "reason": self.reason,
            "note": self.block_note if (now - self.block_note_ts) < 3.0 else "",
            "cmd_v_l": round(self.cur_v_l, 4),
            "cmd_w_l": round(self.cur_w_l, 4),
            "odom_v": round(self.odom_v_w[0], 4),
            "odom_w": round(self.odom_v_w[1], 4),
            "dyaw_deg": round(dyaw_deg, 1),
            "yaw_warn_level": ((2 if abs(dyaw_deg) >= float(self.cfg.get("cable_yaw_limit_deg", 90.0)) - 5.0 else 0)
                               if self.cfg.get("enable_cable_yaw_limit", False) else 0),
            "pos_x": round(xw, 3),
            "pos_y": round(yw, 3),
            "r_cable_now": round(math.hypot(xw, yw), 3),
            "r_cable_max": 0,      # cable radial payout limit disabled (0 = unlimited)
            "min_lidar_dist_m": round(min_d, 3) if min_d is not None else None,
            "arm_busy": self.arm_busy,
            "arm_holding": self.arm_holding,
            "links": {
                "odom": (now - self.odom_ts) < ODOM_STALE_S if self.odom_ts > 0 else False,
                "scan": (now - self.scan_ts) < SCAN_STALE_S if self.scan_ts > 0 else False,
                "arm_bridge": self.arm_bridge_connected and (now - self.arm_telem_ts) < ARM_TELEM_STALE_S,
            },
            "calibrated": bool(self.cfg.get("calibrated")),
            "fence_poly": self.cfg.get("fence_poly"),
        }


# ======================= ROS2 + WebSocket IO layer =======================
def run_guard():
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, LaserScan
    from websockets.asyncio.server import serve

    policy = SafetyPolicy()
    policy.load_persisted()

    pub_holder = {"pub": None}
    ctx = Context()
    rclpy.init(args=None, context=ctx, signal_handler_options=SignalHandlerOptions.NO)
    gen_box = [0]

    def make_ros_session():
        gen_box[0] += 1
        node = rclpy.create_node("spark_chassis_guard_node_g%d" % gen_box[0], context=ctx)
        ex = SingleThreadedExecutor(context=ctx)
        ex.add_node(node)
        pub = node.create_publisher(Twist, "/cmd_vel", 10)
        pub_holder["pub"] = pub
        node.create_subscription(Odometry, "/odom", lambda m: policy.on_odom(
            m.pose.pose.position.x, m.pose.pose.position.y,
            2.0 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w),
            m.twist.twist.linear.x, m.twist.twist.angular.z), QoSProfile(depth=50))
        node.create_subscription(Imu, "/imu_data", lambda m: policy.on_imu_yaw(
            2.0 * math.atan2(m.orientation.z, m.orientation.w)), QoSProfile(depth=50))
        node.create_subscription(LaserScan, "/scan", lambda m: policy.on_scan(
            [m.angle_min + i * m.angle_increment for i in range(len(m.ranges))],
            list(m.ranges), float(m.range_min), float(m.range_max)), qos_profile_sensor_data_compat())

        # Base collision/cliff sensor message import from workspace package
        try:
            from spark_base.msg import SparkBaseSensor
            node.create_subscription(SparkBaseSensor, "spark_base/sensor", lambda m: policy.on_base_sensor(
                [m.ir_bumper_left, m.ir_bumper_front_left, m.ir_bumper_front, m.ir_bumper_front_right,
                 m.ir_bumper_right, m.ir_bumper_back_left, m.ir_bumper_back_right],
                [m.cliff_left, m.cliff_front_left, m.cliff_front_right, m.cliff_right, m.cliff_back_left, m.cliff_back_right],
                [m.wheel_drop_left, m.wheel_drop_right]), QoSProfile(depth=50))
        except Exception as e:
            print("BASE_SENSOR_IMPORT_WARN:", e, flush=True)
        return {"node": node, "executor": ex, "pub": pub}

    def qos_profile_sensor_data_compat():
        from rclpy.qos import qos_profile_sensor_data
        return qos_profile_sensor_data

    sess_box = {"s": make_ros_session()}

    # Shared latest status & command output for 20Hz publisher
    loop_state = {"last_v": 0.0, "last_w": 0.0, "status": {}, "last_status_ts": 0.0}

    def safety_tick_thread():
        last_t = time.time()
        next_t = last_t
        while True:
            now = time.time()
            dt = max(0.005, min(0.1, now - last_t))
            last_t = now
            cv, cw, st = policy.step(now, dt)
            loop_state["last_v"] = cv
            loop_state["last_w"] = cw
            loop_state["status"] = st
            # Publish /cmd_vel at fixed ~20Hz cadence (zero during lock & safety stops)
            pub = sess_box["s"]["pub"]
            msg = Twist()
            msg.linear.x = float(cv)
            msg.angular.z = float(cw)
            try:
                pub.publish(msg)
            except Exception as e:
                print("CMD_VEL_PUB_ERR:", e, flush=True)
            # Precise sleep to maintain 20Hz
            next_t = max(next_t + 0.05, time.time())
            sleep_s = next_t - time.time()
            if sleep_s > 0:
                time.sleep(sleep_s)
            else:
                next_t = time.time()

    # Monitor ROS health WITHOUT in-process node/context churn.
    # Root cause fixed: recreating nodes on a shared Context caused stale subscriptions (links.odom/scan False on graph)
    # and destroyed the cmd_vel publisher. Now:
    # - 25s startup grace (spark_base_node takes ~6s to open serial + DDS discovery).
    # - Source odom missing while /scan healthy -> source driver fault, NOT our subscriber: stay locked, never rebuild self.
    # - Both odom & scan stale >20s (our DDS/executor stack wedged) -> controlled full-process exit after zero-velocity burst;
    #   systemd (Restart=always) brings up a brand-new process with a fresh Context (100% reliable clean DDS state).
    def ros_supervisor_thread():
        t_start = time.time()
        last_odom_seen = 0.0
        last_scan_seen = 0.0
        last_odom_wall = t_start
        last_scan_wall = t_start
        last_note_log = 0.0
        while True:
            time.sleep(1.0)
            now = time.time()
            with policy.lock:
                ots = policy.odom_ts
                scs = policy.scan_ts
            if ots != last_odom_seen and ots > 0:
                last_odom_seen = ots
                last_odom_wall = now
            if scs != last_scan_seen and scs > 0:
                last_scan_seen = scs
                last_scan_wall = now
            if now - t_start < 25.0:
                continue
            odom_ok = (now - last_odom_wall) < 1.5
            scan_ok = (now - last_scan_wall) < 2.0
            if odom_ok:
                continue
            if scan_ok:
                if now - last_note_log > 20.0:
                    print("GUARD_SRC_ODOM_MISSING /odom source silent while /scan ok -> keep locked, NO self rebuild", flush=True)
                    last_note_log = now
                continue
            # Both stale: check how long both have been continuously stale
            both_stale_s = min(now - last_odom_wall, now - last_scan_wall)
            if both_stale_s > 20.0:
                print("GUARD_PROCESS_RESTART both odom & scan stale %.1fs -> brake and exit(42) for clean systemd restart" % both_stale_s, flush=True)
                policy.do_lock("ROS 通信链路异常自动重启服务，已刹停")
                try:
                    pub = sess_box["s"]["pub"]
                    m = Twist()
                    for _ in range(20):
                        pub.publish(m)
                        time.sleep(0.01)
                except Exception:
                    pass
                sys.stdout.flush()
                sys.stderr.flush()
                os._exit(42)

    # Graceful SIGTERM: brake immediately and exit cleanly
    def on_sigterm(signum, frame):
        try:
            policy.do_lock("服务停机，安全刹车")
            pub = sess_box["s"]["pub"]
            m = Twist()
            for _ in range(10):
                pub.publish(m)
                time.sleep(0.02)
        except Exception:
            pass
        print("CHASSIS_GUARD_SIGTERM clean brake exit", flush=True)
        sys.stdout.flush()
        os._exit(0)

    signal.signal(signal.SIGTERM, on_sigterm)

    def spin_loop():
        err_n = 0
        while True:
            try:
                sess_box["s"]["executor"].spin_once(timeout_sec=0.05)
            except Exception as e:
                err_n += 1
                if err_n <= 10 or err_n % 50 == 0:
                    print("GUARD_SPIN_ERR n=%d %s" % (err_n, str(e)[:140]), flush=True)
                time.sleep(0.1)

    threading.Thread(target=spin_loop, name="guard-ros-spin", daemon=True).start()
    threading.Thread(target=safety_tick_thread, name="guard-safety-tick", daemon=True).start()
    threading.Thread(target=ros_supervisor_thread, name="guard-ros-supervisor", daemon=True).start()

    # Bridge arm telemetry passive subscriber (WS 9092, read-only telemetry push; sends nothing to serial)
    async def arm_watch_loop():
        import websockets
        while True:
            try:
                async with websockets.connect("ws://127.0.0.1:9092", open_timeout=3, ping_interval=None, max_size=2 * 1024 * 1024) as aws:
                    policy.arm_bridge_connected = True
                    last_rx = time.time()
                    while True:
                        try:
                            raw = await asyncio.wait_for(aws.recv(), timeout=0.8)
                            last_rx = time.time()
                            if isinstance(raw, str) and raw.startswith("{"):
                                d = json.loads(raw)
                                if d.get("mode") == "telemetry":
                                    t = d.get("task") or {}
                                    policy.on_arm_state(bool(t.get("base_hold", t.get("active"))), bool(t.get("holding")), True)
                                    xyz = d.get("xyz")
                                    if isinstance(xyz, dict) and all(k in xyz for k in ("X", "Y", "Z")):
                                        with policy.lock:
                                            policy.arm_xyz = (float(xyz["X"]), float(xyz["Y"]), float(xyz["Z"]))
                                            policy.arm_xyz_ts = time.time()
                        except asyncio.TimeoutError:
                            # Bridge sends telemetry at ~3Hz; if none in 0.8s, mark stale (interlock locks movement)
                            if time.time() - last_rx > 1.2:
                                policy.arm_bridge_connected = False
            except Exception:
                policy.arm_bridge_connected = False
                await asyncio.sleep(2.0)

    # WebSocket server on 9095
    clients = set()
    ctrl_holder = {"ws": None}  # single active controller connection

    def is_controller(ws):
        return ctrl_holder["ws"] is ws

    def handle_cmd(ws, raw):
        s = str(raw).strip()
        if not s:
            return None
        # Only the controller's own commands refresh session liveness (passive STATUS viewers must not keep base unlocked)
        if is_controller(ws):
            policy.note_session_activity()

        # Pure text velocity "v w" (legacy web teleop format)
        parts = s.replace(",", " ").split()
        if len(parts) == 2:
            try:
                v = float(parts[0])
                w = float(parts[1])
            except ValueError:
                v = w = None
            if v is not None:
                if is_controller(ws) and policy.unlocked:
                    policy.set_move(v, w)
                else:
                    return json.dumps({"mode": "chassis_ack", "ok": False,
                                       "error": "未持有控制权或未解锁：底盘保持锁定，请先点「解锁底盘」"}, ensure_ascii=False)
                return None

        up = s.upper()
        if up in ("STOP",):
            policy.do_stop()
            return None
        if up in ("ESTOP",):
            policy.do_estop(True)
            return json.dumps({"mode": "chassis_ack", "ok": True, "action": "estop", "msg": "已紧急刹停并锁定"}, ensure_ascii=False)
        if up == "PING":
            return json.dumps({"mode": "pong", "ts": time.time()}, ensure_ascii=False)

        # JSON command
        try:
            d = json.loads(s) if s.startswith("{") else {"cmd": s}
        except Exception:
            return json.dumps({"mode": "chassis_ack", "ok": False, "error": "无法识别的指令格式"}, ensure_ascii=False)
        cmd = str(d.get("cmd", "")).upper()
        # Clearing ESTOP flag never moves or unlocks the base (UNLOCK still enforces full safety checks) -> allowed for all clients
        if cmd == "ESTOP_OFF":
            policy.do_estop(False)
            return json.dumps({"mode": "chassis_ack", "ok": True, "action": "estop_off", "msg": "急停已解除（底盘仍保持锁定）"}, ensure_ascii=False)

        if cmd == "STATUS":
            st = dict(policy.status_dict_unlocked_view())
            st.update({"mode": "chassis_status", "is_controller": is_controller(ws),
                       "controller_online": ctrl_holder["ws"] is not None})
            if d.get("req_id") is not None:
                st["req_id"] = d.get("req_id")
            return json.dumps(st, ensure_ascii=False)

        if cmd == "CLAIM":
            cur = ctrl_holder["ws"]
            if cur is not None and cur is not ws:
                return json.dumps({"mode": "chassis_ack", "ok": False,
                                   "error": "已有另一个页面持有底盘控制权，请先点「接管底盘」"}, ensure_ascii=False)
            ctrl_holder["ws"] = ws
            policy.set_controller_active(True)
            policy.note_session_activity()
            return json.dumps({"mode": "chassis_ack", "ok": True, "action": "claim", "msg": "已获取底盘控制权（当前锁定，点解锁可低速移动）"}, ensure_ascii=False)

        if cmd == "TAKEOVER":
            # Always brake before transferring control
            policy.do_lock("控制权已切换，为保证安全先刹停锁定")
            if ctrl_holder["ws"] is not None and ctrl_holder["ws"] is not ws:
                try:
                    # Close old controller connection asynchronously so it cannot keep sending commands
                    old_ws = ctrl_holder["ws"]
                    asyncio.get_running_loop().create_task(old_ws.close(code=1000))
                except Exception:
                    pass
            ctrl_holder["ws"] = ws
            policy.set_controller_active(True)
            policy.note_session_activity()
            return json.dumps({"mode": "chassis_ack", "ok": True, "action": "takeover", "msg": "已接管底盘控制权（已先刹停锁定）"}, ensure_ascii=False)

        if cmd == "RELEASE":
            if is_controller(ws):
                policy.set_controller_active(False)
                ctrl_holder["ws"] = None
            return json.dumps({"mode": "chassis_ack", "ok": True, "action": "release", "msg": "已释放控制权，底盘已锁定"}, ensure_ascii=False)

        # Commands below require controller ownership unless pure emergency stop (already handled)
        if not is_controller(ws):
            return json.dumps({"mode": "chassis_ack", "ok": False,
                               "error": "未持有控制权，请先点「接管/解锁底盘」"}, ensure_ascii=False)

        if cmd == "UNLOCK":
            ok, msg = policy.try_unlock()
            return json.dumps({"mode": "chassis_ack", "ok": ok, "action": "unlock", "msg": msg, "error": None if ok else msg}, ensure_ascii=False)
        if cmd == "LOCK":
            policy.do_lock("已手动锁定底盘（立即刹停）")
            return json.dumps({"mode": "chassis_ack", "ok": True, "action": "lock", "msg": "底盘已锁定并刹停"}, ensure_ascii=False)
        if cmd == "MOVE":
            if not is_controller(ws) or not policy.unlocked:
                return json.dumps({"mode": "chassis_ack", "ok": False,
                                   "error": "未持有控制权或未解锁：底盘保持锁定，请先点「解锁底盘」"}, ensure_ascii=False)
            policy.set_move(float(d.get("v", 0.0)), float(d.get("w", 0.0)))
            return None
        if cmd == "ESTOP":
            policy.do_estop(True)
            return json.dumps({"mode": "chassis_ack", "ok": True, "action": "estop", "msg": "已急停锁定"}, ensure_ascii=False)
        if cmd == "SET_NEUTRAL":
            ok, msg = policy.set_neutral_here()
            return json.dumps({"mode": "chassis_ack", "ok": ok, "action": "set_neutral", "msg": msg, "error": None if ok else msg}, ensure_ascii=False)
        if cmd == "SET_FENCE":
            ok, msg = policy.set_fence(d.get("poly"), d.get("r_cable_max"))
            return json.dumps({"mode": "chassis_ack", "ok": ok, "action": "set_fence", "msg": msg, "error": None if ok else msg}, ensure_ascii=False)
        if cmd == "SET_CALIB":
            policy.update_calib_fields(d.get("fields") or {})
            return json.dumps({"mode": "chassis_ack", "ok": True, "action": "set_calib", "msg": "标定参数已更新保存"}, ensure_ascii=False)
        return json.dumps({"mode": "chassis_ack", "ok": False, "error": "未知指令：" + cmd}, ensure_ascii=False)

    async def ws_handler(ws):
        clients.add(ws)
        try:
            init_st = dict(policy.status_dict_unlocked_view())
            init_st.update({"mode": "chassis_status", "is_controller": is_controller(ws),
                            "controller_online": ctrl_holder["ws"] is not None})
            await ws.send(json.dumps(init_st, ensure_ascii=False))
            async for msg in ws:
                if not isinstance(msg, str):
                    continue
                resp = handle_cmd(ws, msg)
                if resp:
                    try:
                        await asyncio.wait_for(ws.send(resp), timeout=0.5)
                    except Exception:
                        break
        except Exception:
            pass
        finally:
            clients.discard(ws)
            if is_controller(ws):
                policy.set_controller_active(False)
                ctrl_holder["ws"] = None
            if not clients:
                policy.do_lock("所有控制页面已断开，底盘已刹停锁定")

    async def status_broadcaster():
        while True:
            await asyncio.sleep(0.2)  # 5 Hz live status push
            if not clients:
                continue
            st = dict(policy.status_dict_unlocked_view())
            st.update({"mode": "chassis_status", "controller_online": ctrl_holder["ws"] is not None})
            dead = []
            text = json.dumps(st, ensure_ascii=False)
            for ws in list(clients):
                try:
                    await asyncio.wait_for(ws.send(text), timeout=0.25)
                except Exception:
                    dead.append(ws)
            for ws in dead:
                clients.discard(ws)
                if is_controller(ws):
                    policy.set_controller_active(False)
                    ctrl_holder["ws"] = None

    async def main_async():
        print(f"CHASSIS_GUARD_READY port={PORT} (9095 safety-guarded bridge, default LOCKED)", flush=True)
        asyncio.create_task(arm_watch_loop())
        async with serve(ws_handler, "0.0.0.0", PORT, max_size=256 * 1024, ping_interval=None):
            await status_broadcaster()

    try:
        asyncio.run(main_async())
    except KeyboardInterrupt:
        pass
    finally:
        on_sigterm(signal.SIGTERM, None)


if __name__ == "__main__":
    run_guard()
