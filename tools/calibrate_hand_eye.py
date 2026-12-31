#!/usr/bin/env python3
"""Hand-eye (camera optical -> arm P2220 frame) rigid calibration via Kabsch SVD.

Convention:
    P_arm = R @ P_cam + t
where:
    P_cam is a 3D point in the RealSense color optical frame in mm, back-projected
          from pixel (u, v) with aligned depth d (mm):
          P_cam = [ (u - cx) * d / fx, (v - cy) * d / fy, d ]
    P_arm is the corresponding measured position in the arm bridge P2220 frame (mm).

Usage:
  1) Self-test with synthetic noisy data (no hardware needed):
       python3 tools/calibrate_hand_eye.py --self-test
  2) Fit from an existing JSON list of pairs:
       python3 tools/calibrate_hand_eye.py --fit-only samples.json --out calib_out.json
     where samples.json is [{"P_arm": [x,y,z], "P_cam": [X,Y,Z]}, ...] (>= 6 points, 20+ recommended).
  3) Semi-manual interactive collection (SAFE: never commands arm motion):
       python3 tools/calibrate_hand_eye.py --interactive --out calib_new.json
     You place a distinct marker on the box or move the arm tip to a known P2220 point
     and keep it STILL; the script only READS current arm P2220 over the bridge WS and
     the marker's median aligned depth in a small ROI, then computes R and t.
"""
import argparse
import json
import math
import os
import sys

import numpy as np


def kabsch(P_src, P_dst):
    """Return R, t minimizing sum ||R @ p_src + t - p_dst||^2 with det(R) = +1."""
    P_src = np.asarray(P_src, dtype=float)
    P_dst = np.asarray(P_dst, dtype=float)
    assert P_src.shape == P_dst.shape and P_src.ndim == 2 and P_src.shape[1] == 3
    assert P_src.shape[0] >= 4, "Need at least 4 non-coplanar points (>=6 recommended)"
    mu_s = P_src.mean(axis=0)
    mu_d = P_dst.mean(axis=0)
    H = (P_src - mu_s).T @ (P_dst - mu_d)
    U, _S, Vt = np.linalg.svd(H)
    dsign = float(np.sign(np.linalg.det(Vt.T @ U.T)))
    D = np.diag([1.0, 1.0, dsign])
    R = Vt.T @ D @ U.T
    t = mu_d - R @ mu_s
    return R, t


def fit_with_metrics(samples):
    P_src = np.array([s["P_cam"] for s in samples], dtype=float)
    P_dst = np.array([s["P_arm"] for s in samples], dtype=float)
    R, t = kabsch(P_src, P_dst)
    pred = (R @ P_src.T).T + t
    errs = np.linalg.norm(pred - P_dst, axis=1)

    # Leave-one-out cross validation
    loo_errs = []
    for i in range(len(samples)):
        tr = [s for j, s in enumerate(samples) if j != i]
        Ri, ti = kabsch([s["P_cam"] for s in tr], [s["P_arm"] for s in tr])
        pi = Ri @ P_src[i] + ti
        loo_errs.append(float(np.linalg.norm(pi - P_dst[i])))

    return R, t, {
        "train_rms_mm": float(np.sqrt(np.mean(errs ** 2))),
        "train_max_mm": float(errs.max()),
        "loo_mean_mm": float(np.mean(loo_errs)),
        "loo_max_mm": float(np.max(loo_errs)),
        "n_points": int(len(samples)),
    }


def self_test():
    # Multi-seed statistical check: sensor noise sigma = 1.0 mm on 25 workspace points
    for seed in (42, 7, 19, 123, 2026):
        rng = np.random.default_rng(seed)
        rx, ry, rz = np.radians([65.0, -12.0, 24.0])
        Rx = np.array([[1, 0, 0], [0, math.cos(rx), -math.sin(rx)], [0, math.sin(rx), math.cos(rx)]])
        Ry = np.array([[math.cos(ry), 0, math.sin(ry)], [0, 1, 0], [-math.sin(ry), 0, math.cos(ry)]])
        Rz = np.array([[math.cos(rz), -math.sin(rz), 0], [math.sin(rz), math.cos(rz), 0], [0, 0, 1]])
        R_true = Rz @ Ry @ Rx
        t_true = np.array([-25.0, 30.0, 380.0])
        P_cam = rng.uniform([-90, -100, 350], [90, 100, 550], size=(25, 3))
        noise = rng.normal(0.0, 1.0, size=(25, 3))
        P_arm = (R_true @ P_cam.T).T + t_true + noise
        samples = [{"P_cam": P_cam[i].tolist(), "P_arm": P_arm[i].tolist()} for i in range(25)]
        R_fit, t_fit, m = fit_with_metrics(samples)
        assert abs(np.linalg.det(R_fit) - 1.0) < 1e-12
        r_err_deg = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R_fit.T @ R_true) - 1.0) / 2.0))))
        t_err_mm = float(np.linalg.norm(t_fit - t_true))
        print(f"[SELF-TEST seed={seed}] rot_err={r_err_deg:.4f} deg, t_err={t_err_mm:.3f} mm, LOO mean={m['loo_mean_mm']:.3f} mm")
        assert r_err_deg < 0.6 and t_err_mm < 4.0 and m["loo_mean_mm"] < 3.5
    print("PASS calibrate_hand_eye self-test (5 random seeds all within expected noise bounds)")
    return True


def run_fit_only(samples_path, out_path):
    samples = json.load(open(samples_path, encoding="utf-8"))
    R, t, m = fit_with_metrics(samples)
    cal = {
        "model": "kabsch_3d_rigid",
        "R": R.tolist(),
        "t": t.tolist(),
        **m,
    }
    json.dump(cal, open(out_path, "w", encoding="utf-8"), ensure_ascii=False, indent=2)
    print(json.dumps({k: v for k, v in cal.items() if k not in ("R", "t")}, ensure_ascii=False, indent=2))
    print("Saved:", out_path)
    print("Note: also copy R and t into config/calib_3d_v2.json together with camera intrinsics K=[fx,fy,cx,cy] if you use depth_boxes.")


def interactive_collect(out_path, bridge_ws="ws://127.0.0.1:9092"):
    """Safe interactive sampling: never moves arm; reads P2220 via bridge telemetry and marker via RGB-D."""
    try:
        import asyncio, websockets, rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import Image, CameraInfo
        import cv2
    except ImportError as e:
        print("Interactive mode requires ROS2 Python (rclpy, sensor_msgs), opencv and websockets:", e)
        sys.exit(2)

    # Default 25-point reference grid in safe workspace (mm, P2220 frame)
    xs = [190, 230, 270, 310]
    ys = [-80, -40, 0, 40, 80]
    zs = [22, 42]
    grid = []
    for x in xs:
        for y in ys:
            for z in zs:
                grid.append((float(x), float(y), float(z)))
    grid = grid[:25]  # 20 to 25 points is enough; user can press 's' to stop early when >=12

    print("=" * 72)
    print("安全说明：本脚本绝不主动移动机械臂。请你自己操作机械臂移动到每个参考点附近，")
    print("让吸盘下方对着一个清晰的标志点/物块中心并保持静止 1 秒以上，然后回到终端按 Enter。")
    print("按 's' 再 Enter 可提前结束（至少采集 12 点），按 'q' 放弃。")
    print("=" * 72)
    input("确认现场安全、机械臂周围无障碍后按 Enter 开始...")

    ctx = Context()
    rclpy.init(args=None, context=ctx, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("hand_eye_interactive_calib", context=ctx)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(node)
    state = {"rgb": None, "depth": None, "K": None, "P2220": None, "ok": False}

    node.create_subscription(Image, "/camera/color/image_raw",
                             lambda m: state.__setitem__("rgb", np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3).copy()),
                             qos_profile_sensor_data)
    node.create_subscription(Image, "/camera/aligned_depth_to_color/image_raw",
                             lambda m: state.__setitem__("depth", np.frombuffer(m.data, np.uint8).reshape(m.height, m.width).astype(np.uint16).copy() if m.encoding != "32FC1" else np.frombuffer(m.data, np.float32).reshape(m.height, m.width).copy() * 1000.0),
                             qos_profile_sensor_data)

    def cb_info(m):
        state["K"] = [float(m.k[0]), float(m.k[4]), float(m.k[2]), float(m.k[5])]

    node.create_subscription(CameraInfo, "/camera/color/camera_info", cb_info, qos_profile_sensor_data)

    async def read_p2220_once():
        async with websockets.connect(bridge_ws, open_timeout=4) as ws:
            # Send read-only P2220 query (query string expected by bridge)
            for cmd in ("P2220", "PING"):
                await ws.send(cmd)
                break
            t0 = __import__("time").time()
            while __import__("time").time() - t0 < 3.0:
                raw = await asyncio.wait_for(ws.recv(), 2)
                msg = json.loads(raw)
                if msg.get("mode") == "telemetry" and msg.get("xyz"):
                    return msg["xyz"]
            raise RuntimeError("No telemetry xyz received from bridge")

    samples = []
    for idx, (gx, gy, gz) in enumerate(grid):
        while True:
            cmd = input(f"[{idx+1}/25] 参考网格建议 ({gx:.0f},{gy:.0f},{gz:.0f})。移臂停稳后按 Enter 采集 / s 结束 / q 放弃: ").strip().lower()
            if cmd == "q":
                sys.exit(1)
            if cmd == "s" and len(samples) >= 12:
                break
            if cmd != "" and cmd != "s":
                continue
            # Spin camera callbacks
            for _ in range(20):
                ex.spin_once(timeout_sec=0.02)
            P_arm = asyncio.run(read_p2220_once())
            # Here user reads a high-contrast marker on the table surface directly beneath nozzle:
            d = state["depth"]
            K = state["K"]
            if d is None or K is None:
                print("  尚未收到深度或相机内参，重试本点")
                continue
            # Save annotated preview with crosshair grid so user can click marker pixel
            u_in = input("  请输入标志点像素 u（图像宽640，中心约320），或按 Enter 取消本点: ").strip()
            v_in = input("  请输入标志点像素 v（图像高480，中心约240）: ").strip()
            if not u_in.isdigit() or not v_in.isdigit():
                continue
            u, v = int(u_in), int(v_in)
            roi = d[max(0, v-5):v+6, max(0, u-5):u+6]
            valid = roi[(roi > 50) & (roi < 1200)]
            if len(valid) < 5:
                print("  该区域有效深度点不足，换个位置重试")
                continue
            depth_mm = float(np.median(valid))
            fx, fy, cx, cy = K
            P_cam = [(u - cx) * depth_mm / fx, (v - cy) * depth_mm / fy, depth_mm]
            # P_arm for marker placed on table directly under nozzle = measured nozzle tip XYZ:
            # enter nozzle tip offset if needed; default offset (0,0,0) means marker is AT current P2220 point (e.g. pen tip held in suction cup).
            samples.append({"P_arm": list(map(float, P_arm)), "P_cam": P_cam, "pixel_uv": [u, v], "depth_mm": depth_mm})
            print(f"  已记录 {len(samples)} 点: P_arm={[round(x,1) for x in P_arm]} P_cam={[round(x,1) for x in P_cam]}")
            break

    R, t, m = fit_with_metrics(samples)
    out = {"model": "kabsch_3d_rigid", "R": R.tolist(), "t": t.tolist(), "K": state["K"], **m, "samples": samples}
    json.dump(out, open(out_path, "w", encoding="utf-8"), ensure_ascii=False, indent=2)
    print("拟合完成:", m, "->", out_path)


def main():
    ap = argparse.ArgumentParser(description="Kabsch hand-eye calibration (P_arm = R*P_cam + t)")
    ap.add_argument("--self-test", action="store_true", help="Run synthetic noise test without hardware")
    ap.add_argument("--fit-only", metavar="SAMPLES_JSON", help="Fit from JSON list of {P_arm, P_cam} pairs")
    ap.add_argument("--interactive", action="store_true", help="Interactive safe sampling (never commands arm motion)")
    ap.add_argument("--out", default="calib_new.json", help="Output JSON path")
    ap.add_argument("--bridge-ws", default="ws://127.0.0.1:9092", help="Bridge WebSocket for reading P2220")
    args = ap.parse_args()
    if args.self_test:
        self_test()
    elif args.fit_only:
        run_fit_only(args.fit_only, args.out)
    elif args.interactive:
        interactive_collect(args.out, args.bridge_ws)
    else:
        ap.print_help()


if __name__ == "__main__":
    main()
