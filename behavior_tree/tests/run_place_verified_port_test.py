#!/usr/bin/env python3
"""Build libarm_bridge_bt.so into isolated build_pv and run place_verified port tests (mock WS 19094 only, zero robot motion)."""
import json, os, subprocess, time

BT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BLD = os.path.join(BT_DIR, "build_pv")
os.makedirs(BLD, exist_ok=True)
BT_INC = "/opt/ros/humble/include"
BT_LIB = "/opt/ros/humble/lib/libbehaviortree_cpp_v3.so"
BT_LDIR = "/opt/ros/humble/lib"


def sh(cmd, timeout=90, env=None):
    r = subprocess.run(cmd, shell=True, capture_output=True, text=False, timeout=timeout, env=env)
    return r.returncode, (r.stdout or b"").decode("utf-8", "replace"), (r.stderr or b"").decode("utf-8", "replace")


rc, out, err = sh(f"g++ -std=c++17 -shared -fPIC -O2 -DBT_PLUGIN_EXPORT -I{BT_INC} -L{BT_LDIR} {BT_LIB} -lament_index_cpp "
                  f"{BT_DIR}/src/arm_nodes.cpp -o {BLD}/libarm_bridge_bt.so")
print("BUILD_PLUGIN rc=", rc)
if rc != 0:
    print(err[-2000:])
    raise SystemExit(1)

rc, out, err = sh(f"g++ -std=c++17 -O2 {BT_DIR}/tests/test_place_verified_port.cpp -I{BT_INC} -L{BT_LDIR} {BT_LIB} "
                  f"-lament_index_cpp -Wl,-rpath,{BT_LDIR} -o {BLD}/test_place_verified_port -pthread")
print("BUILD_TEST rc=", rc)
if rc != 0:
    print(err[-2000:])
    raise SystemExit(1)

mock_log = open("/tmp/mock_pv_ws.log", "w")
mp = subprocess.Popen(["python3", "-u", os.path.join(BT_DIR, "tests", "mock_place_verify_ws.py")],
                      stdout=mock_log, stderr=subprocess.STDOUT, start_new_session=True)
time.sleep(1.2)
try:
    env = dict(os.environ, LD_LIBRARY_PATH=BT_LDIR + ":" + os.environ.get("LD_LIBRARY_PATH", ""))
    rc, out, err = sh(f"{BLD}/test_place_verified_port {BLD}", timeout=30, env=env)
    print(out)
    if err:
        print("ERR_TAIL:", err[-300:])
    summary = {"rc": rc, "passed": "PLACE_VERIFIED_PORT_SUMMARY: 5/5 PASS" in out, "output": out, "ts": time.time()}
    json.dump(summary, open(os.path.join(BT_DIR, "place_verified_port_test.json"), "w"), ensure_ascii=False, indent=2)
    print("PV_PORT_ALL_PASS:", summary["passed"])
    raise SystemExit(0 if summary["passed"] else 1)
finally:
    mp.terminate()
