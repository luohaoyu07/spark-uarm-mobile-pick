"""Standalone YOLOv5-Lite detection service over WebSocket (port 9093).
Independent from the uArm bridge (9092): never touches serial or moves the arm.

Streams latest bounding boxes as compact JSON (viewer draws boxes over its own MJPEG stream,
so no extra image bandwidth is used).
Protocol:
  Server -> Client:
    {"mode":"ready", "service":"yolo-lite", "cam":"main", "conf":0.25, "classes":[...], "classes_zh":{...}}
    {"mode":"dets", "cam":"main", "ts":..., "img_w":640, "img_h":480, "infer_ms":73.0, "fps":9.5, "paused":false, "dets":[...]}
    {"mode":"state", "cam":"main", "conf":0.25, "paused":false}
    {"mode":"pong", "ts":...}
  Client -> Server (plain text):
    "PING" | "GET" | "PAUSE" | "RESUME" | "CAM main" | "CAM side" | "CONF 0.35"
"""
import asyncio
import json
import os
import sys
import threading
import time

os.environ.setdefault("OMP_NUM_THREADS", "2")
os.environ.setdefault("MKL_NUM_THREADS", "2")

import numpy as np
import torch
torch.set_num_threads(2)

import signal
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from websockets.asyncio.server import serve

PORT = 9093
BASE_DIR = os.environ.get("SPARK_YOLO_DIR") or os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BASE_DIR)
from lite_loader import load_lite_model, infer_bgr

TOPIC_MAP = {
    "main": "/camera/color/image_raw",
    "side": "/camera/cam_arm/color/image_raw",
}
CLASSES_ZH = {
    "clock": "闹钟",
    "cup": "水杯",
    "bear": "小熊",
    "water": "水瓶",
    "red": "红色物",
    "vegetables": "蔬菜",
    "banana": "香蕉",
}
INTERVAL = 0.085   # target ~10-11 Hz inference cadence for live tracking


class DetState:
    def __init__(self):
        self.lock = threading.Lock()
        self.frames = {}        # cam -> (seq, bgr ndarray)
        self.seq_counter = {"main": 0, "side": 0}
        self.cam = "main"
        self.conf = 0.25
        self.paused = False
        self.last_payload = None
        self.last_infer_ts = 0.0
        self.fps_est = 0.0


state = DetState()


_SESSION_GEN = [0]


def _make_ros_session():
    # Isolated Context + isolated SingleThreadedExecutor; unique node suffix on rebuild avoids stale DDS endpoint caches.
    _SESSION_GEN[0] += 1
    gen = _SESSION_GEN[0]
    ctx = Context()
    try:
        rclpy.init(args=None, context=ctx, signal_handler_options=SignalHandlerOptions.NO)
    except TypeError:
        rclpy.init(args=None, context=ctx)
    node = rclpy.create_node("yolo_detect_service_node_g%d" % gen, context=ctx)
    executor = SingleThreadedExecutor(context=ctx)
    executor.add_node(node)

    def mk_cb(cam_key):
        def cb(m):
            a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
            bgr = a if m.encoding == "bgr8" else a[:, :, ::-1].copy()
            with state.lock:
                bgr_c = bgr.copy()
                state.seq_counter[cam_key] += 1
                state.frames[cam_key] = (state.seq_counter[cam_key], bgr_c)
        return cb

    for k, topic in TOPIC_MAP.items():
        node.create_subscription(Image, topic, mk_cb(k), qos_profile_sensor_data)
    return {"ctx": ctx, "node": node, "executor": executor}


def _close_ros_session(sess):
    if not sess:
        return
    for fn in (
        lambda: sess["executor"].remove_node(sess["node"]),
        lambda: sess["node"].destroy_node(),
        lambda: sess["executor"].shutdown(timeout_sec=0.5),
        lambda: sess["ctx"].shutdown(),
    ):
        try:
            fn()
        except Exception:
            pass


def ros_spin_loop():
    sess = _make_ros_session()
    err_n = 0
    with state.lock:
        last_seq_sum = sum(state.seq_counter.values())
    last_change_ts = time.time()
    rebuild_hist = []

    while True:
        try:
            sess["executor"].spin_once(timeout_sec=0.2)
        except Exception as e:
            err_n += 1
            if err_n <= 10 or err_n % 50 == 0:
                print("ROS spin err (n=%d): %s" % (err_n, str(e)[:160]), flush=True)
            time.sleep(0.2)

        with state.lock:
            seq_sum = sum(state.seq_counter.values())
        now_t = time.time()
        if seq_sum != last_seq_sum:
            last_seq_sum = seq_sum
            last_change_ts = now_t
            continue

        # Self-heal: in-process Context recreation on this NUC's FastDDS permanently loses delivery.
        # Exit process and let systemd (Restart=always) launch a clean process with UDPv4 transport.
        if now_t - last_change_ts > 10.0:
            print("YOLO_EXIT_FOR_SYSTEMD_RESTART reason=no_frames_for_10s", flush=True)
            sys.stdout.flush()
            sys.stderr.flush()
            os._exit(1)


def state_public():
    with state.lock:
        return {"mode": "state", "cam": state.cam, "conf": state.conf, "paused": state.paused}


def handle_client_msg(raw):
    s = str(raw).strip().upper()
    if s == "PING":
        return {"mode": "pong", "ts": time.time()}
    if s == "GET":
        with state.lock:
            if state.paused or not state.last_payload:
                st = state_public()
                st["dets"] = []
                return st
            pl = dict(state.last_payload)
            pl["dets"] = list(state.last_payload.get("dets") or [])
            return pl
    if s == "PAUSE":
        with state.lock:
            state.paused = True
        return state_public()
    if s == "RESUME":
        with state.lock:
            state.paused = False
        return state_public()
    parts = s.split()
    if len(parts) == 2 and parts[0] == "CAM" and parts[1].lower() in TOPIC_MAP:
        with state.lock:
            state.cam = parts[1].lower()
        return state_public()
    if len(parts) == 2 and parts[0] == "CONF":
        try:
            c = max(0.10, min(0.90, float(parts[1])))
            with state.lock:
                state.conf = c
            return state_public()
        except ValueError:
            pass
    return {"mode": "error", "error": "unknown command: " + str(raw)[:40]}


async def inference_worker(broadcast_fn):
    model_path = os.path.join(BASE_DIR, "best.pt")
    model, names = await asyncio.to_thread(load_lite_model, model_path)
    print("MODEL_READY classes=%s" % (names,), flush=True)
    classes_zh = {str(k): CLASSES_ZH.get(str(k), str(k)) for k in (names.values() if isinstance(names, dict) else names)}
    names_list = list(names.values()) if isinstance(names, dict) else list(names)

    # Ready greeting broadcast handled by per-connection on-connect send; store metadata on state
    state.classes_meta = (names_list, classes_zh)

    last_seq = {"main": -1, "side": -1}
    loop = asyncio.get_running_loop()
    fps_hist = []

    while True:
        t_tick = time.time()
        with state.lock:
            cam = state.cam
            conf = state.conf
            paused = state.paused
            item = state.frames.get(cam)

        if not paused and item is not None and item[0] != last_seq[cam]:
            seq, bgr = item
            last_seq[cam] = seq
            t0 = time.time()
            try:
                dets = await loop.run_in_executor(None, lambda: infer_bgr(model, names, bgr, conf, 0.45, 640))
            except Exception as e:
                print("INFER_ERR:", repr(e), flush=True)
                dets = []
            dt_ms = (time.time() - t0) * 1000.0
            now = time.time()
            fps_hist.append(now)
            fps_hist[:] = [t for t in fps_hist if now - t < 3.0]
            fps = len(fps_hist) / 3.0
            payload = {
                "mode": "dets",
                "cam": cam,
                "ts": now,
                "img_w": bgr.shape[1],
                "img_h": bgr.shape[0],
                "infer_ms": round(dt_ms, 1),
                "fps": round(fps, 1),
                "paused": False,
                "dets": dets,
            }
            with state.lock:
                state.last_payload = payload
            await broadcast_fn(json.dumps(payload, ensure_ascii=False))
        else:
            # if paused, NEVER resend stale cached boxes -> always send empty dets so UI never shows ghost boxes
            if paused and now_minus(state.last_infer_ts) > 0.5:
                state.last_infer_ts = time.time()
                pl = {"mode": "dets", "cam": cam, "ts": time.time(), "img_w": 640, "img_h": 480,
                      "infer_ms": 0.0, "fps": 0.0, "paused": True, "dets": []}
                await broadcast_fn(json.dumps(pl, ensure_ascii=False))

        elapsed = time.time() - t_tick
        await asyncio.sleep(max(0.02, INTERVAL - elapsed))


def now_minus(ts):
    return time.time() - ts


async def main():
    threading.Thread(target=ros_spin_loop, name="yolo-ros-spin", daemon=True).start()
    clients = set()

    async def broadcast(text):
        if not clients:
            return
        async def _send_one(ws):
            try:
                await asyncio.wait_for(ws.send(text), timeout=0.35)
                return None
            except Exception:
                return ws
        # Concurrent send so a slow/background tab never blocks live detections for everyone else
        res = await asyncio.gather(*[_send_one(ws) for ws in list(clients)], return_exceptions=True)
        for r in res:
            if r is not None and not isinstance(r, Exception):
                clients.discard(r)

    worker_task = None

    async def handler(ws):
        clients.add(ws)
        try:
            meta = getattr(state, "classes_meta", (list(CLASSES_ZH.keys()), CLASSES_ZH))
            with state.lock:
                cam, conf, paused = state.cam, state.conf, state.paused
            await ws.send(json.dumps({
                "mode": "ready", "service": "yolo-lite", "cam": cam, "conf": conf,
                "paused": paused, "classes": meta[0], "classes_zh": meta[1],
            }, ensure_ascii=False))
            async for message in ws:
                # run inference toggle controls immediately, do not block inference thread
                resp = handle_client_msg(message)
                if resp is not None:
                    await ws.send(json.dumps(resp, ensure_ascii=False))
        except Exception:
            pass
        finally:
            clients.discard(ws)

    async with serve(handler, "0.0.0.0", PORT):
        print("YOLO_DETECT_READY port=%d" % PORT, flush=True)
        worker_task = asyncio.create_task(inference_worker(broadcast))
        try:
            await worker_task
        except asyncio.CancelledError:
            pass


def _on_sigterm(signum, frame):
    print("YOLO_DETECT_SIGTERM clean exit", flush=True)
    os._exit(0)

if __name__ == "__main__":
    signal.signal(signal.SIGTERM, _on_sigterm)
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
