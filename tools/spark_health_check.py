#!/usr/bin/env python3
"""Spark platform one-click read-only health check (never sends motion commands)."""
import os, sys, time, json, subprocess, socket, asyncio, urllib.request

def sh(cmd):
    p = subprocess.run(["bash", "-lc", cmd], capture_output=True, text=True, timeout=15)
    return (p.stdout or "").strip()

report = {"ts": time.strftime("%Y-%m-%d %H:%M:%S"), "checks": {}}
C = report["checks"]

# 1. USB devices
lsusb = sh("lsusb")
C["usb_uarm_arduino"] = ("2341:0042" in lsusb or "Arduino" in lsusb)
C["usb_chassis_ch340"] = ("1a86:7523" in lsusb or "QinHeng" in lsusb)
C["usb_d435_camera"] = ("8086:" in lsusb)
C["tty_uarm"] = os.path.exists("/dev/uarm")
C["tty_sparkBase"] = os.path.exists("/dev/sparkBase")

# 2. Processes
pg = sh("pgrep -af 'arm_web_bridge.py|yolo_detect_service.py|realsense2_camera_node|spark_base_node|nav2_container'")
lines = [l for l in pg.splitlines() if "bash -c" not in l and "pgrep" not in l]
C["bridge_count"] = sum(1 for l in lines if "arm_web_bridge.py" in l)
C["yolo_count"] = sum(1 for l in lines if "yolo_detect_service.py" in l)
C["main_camera_running"] = any("realsense2_camera_node" in l and "cam_arm" not in l for l in lines)
C["nav2_container_running"] = any("nav2_container" in l for l in lines)

# 3. Bridge WebSocket PING + telemetry (read-only, sends ARM_OFF? No, never send ARM_OFF! Only listen & TUNE_GET)
async def bridge_check():
    import websockets
    t0 = time.time()
    try:
        async with websockets.connect("ws://127.0.0.1:9092", open_timeout=3, ping_interval=None) as ws:
            lat_ms = None
            task_info = {}
            t_start = time.time()
            while time.time() - t_start < 3.0:
                raw = await asyncio.wait_for(ws.recv(), timeout=2.5)
                d = json.loads(raw)
                if isinstance(d, dict):
                    if lat_ms is None and "xyz" in d:
                        lat_ms = round((time.time() - t0) * 1000, 1)
                    if "task" in d:
                        task_info = {"state": d["task"].get("state"), "active": d["task"].get("active"),
                                     "holding": d["task"].get("holding")}
                    if "xyz" in d and task_info:
                        return {"ok": True, "latency_ms": lat_ms, "xyz": d["xyz"], "task": task_info}
        return {"ok": False, "err": "timeout"}
    except Exception as e:
        return {"ok": False, "err": str(e)[:100]}

C["bridge_ws_9092"] = asyncio.run(bridge_check())

# 4. YOLO service port & PING
try:
    s = socket.create_connection(("127.0.0.1", 9093), timeout=3)
    s.close()
    C["yolo_port_9093_open"] = True
except Exception as e:
    C["yolo_port_9093_open"] = False

# 5. BT live dashboard HTTP
try:
    r = urllib.request.urlopen("http://127.0.0.1:19095/state", timeout=3)
    d = json.loads(r.read())
    C["bt_dashboard_19095"] = {"ok": True, "scen_id": d.get("scen_id"), "title": d.get("title")}
except Exception as e:
    C["bt_dashboard_19095"] = {"ok": False, "err": str(e)[:80]}

# 6. Systemd services status
C["systemd_units"] = {}
for u in ("spark-bt-sim.service", "spark-arm-bridge.service", "spark-yolo.service"):
    C["systemd_units"][u] = {
        "enabled": sh(f"systemctl is-enabled {u}"),
        "active": sh(f"systemctl is-active {u}")
    }

# 7. Thermal & load & memory
temps = []
for f in os.listdir("/sys/class/thermal"):
    if f.startswith("thermal_zone"):
        try:
            temps.append(int(open(f"/sys/class/thermal/{f}/temp").read().strip()) / 1000.0)
        except Exception:
            pass
C["cpu_max_temp_c"] = round(max(temps), 1) if temps else None
C["load_avg_1min"] = round(os.getloadavg()[0], 2)
mem = sh("free -m | awk '/Mem:/{print $2, $3, $7}'").split()
if len(mem) == 3:
    C["mem_total_mb"], C["mem_used_mb"], C["mem_avail_mb"] = [int(x) for x in mem]

out = os.environ.get("SPARK_HEALTH_OUT", os.path.join(os.path.dirname(os.path.abspath(__file__)), "health_report.json"))
json.dump(report, open(out, "w"), ensure_ascii=False, indent=2)
print("HEALTH_REPORT_JSON:" + json.dumps(report, ensure_ascii=False))
sys.stdout.flush()
