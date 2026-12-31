#!/usr/bin/env python3
"""Compile v2 BT plugins into isolated build_v2/ (NEVER touching running service's build/) and run tests.
Also runs real-bridge AcquireBridgeTarget tests (read-only DEPTH_BOXES) and race-mock BridgePickAt tests.
"""
import json
import os
import subprocess
import sys
import time

BT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BLD = os.path.join(BT_DIR, "build_v2")
os.makedirs(BLD, exist_ok=True)

BT_INC = "/opt/ros/humble/include"
BT_LIB = "/opt/ros/humble/lib/libbehaviortree_cpp_v3.so"
BT_LDIR = "/opt/ros/humble/lib"


def run(cmd, timeout=60, env=None):
    r = subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=timeout, env=env)
    return r.returncode, r.stdout, r.stderr


# 1. Compile plugins into build_v2
common = f"-std=c++17 -shared -fPIC -O2 -DBT_PLUGIN_EXPORT -I{BT_INC} -L{BT_LDIR} {BT_LIB} -lament_index_cpp"
for name, src in [("libpick_safety_bt.so", "src/safety_nodes.cpp"), ("libarm_bridge_bt.so", "src/arm_nodes.cpp")]:
    rc, out, err = run(f"g++ {common} {BT_DIR}/{src} -o {BLD}/{name}")
    print(f"BUILD {name} rc={rc}")
    if rc != 0:
        print(err)
        sys.exit(1)

# 2. Compile test binary
exe = os.path.join(BLD, "bt_v2_plugin_test")
rc, out, err = run(
    f"g++ -std=c++17 -O2 {BT_DIR}/tests/bt_v2_plugin_test.cpp -I{BT_INC} -L{BT_LDIR} {BT_LIB} -lament_index_cpp "
    f"-Wl,-rpath,{BT_LDIR} -o {exe} -pthread")
print(f"BUILD bt_v2_plugin_test rc={rc}")
if rc != 0:
    print(err)
    sys.exit(1)

# 3. Query real bridge DEPTH_BOXES read-only to get current reachable box XY for exact expectation
import asyncio
import websockets


async def get_reach_box():
    async with websockets.connect("ws://127.0.0.1:9092") as w:
        await w.send("DEPTH_BOXES")
        for _ in range(40):
            d = json.loads(await asyncio.wait_for(w.recv(), timeout=3.0))
            if d.get("mode") == "depth_boxes":
                r = [b for b in d.get("boxes", []) if b.get("reachable")]
                return (r[0]["X"], r[0]["Y"], len(d.get("boxes", [])), len(r)) if r else None
    return None


box_info = asyncio.run(get_reach_box())
print("LIVE_REACH_BOX_INFO:", box_info)

# 4. Start mock race bridge (19093)
mock_log = open("/tmp/mock_bridge_v2_race.log", "w")
mock_p = subprocess.Popen(["python3", "-u", os.path.join(BT_DIR, "tests", "mock_bridge_v2_race.py")],
                          stdout=mock_log, stderr=subprocess.STDOUT, start_new_session=True)
time.sleep(1.2)

try:
    env = dict(os.environ)
    env["LD_LIBRARY_PATH"] = BT_LDIR + ":" + env.get("LD_LIBRARY_PATH", "")
    args = [exe, BLD]
    if box_info:
        args += ["--live", f"--exp_xy={box_info[0]},{box_info[1]}"]
    r = subprocess.run(args, capture_output=True, text=True, timeout=90, env=env)
    print(r.stdout)
    if r.stderr:
        print("STDERR:", r.stderr[-500:])
    open(os.path.join(BLD, "bt_v2_test_output.txt"), "w").write(r.stdout + "\nSTDERR:\n" + r.stderr)
    summary = {"returncode": r.returncode, "box_info": box_info, "ts": time.time()}
    json.dump(summary, open(os.path.join(BLD, "bt_v2_test_summary.json"), "w"), indent=2)
    print("BT_V2_RUNNER_RC:", r.returncode)
    sys.exit(r.returncode)
finally:
    mock_p.terminate()
