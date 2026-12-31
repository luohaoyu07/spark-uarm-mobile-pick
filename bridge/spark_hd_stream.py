#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Low-latency high-quality JPEG-over-WebSocket video stream for main D435 color camera.
Port: 9094. Pure read-only on ROS2 camera topic (/camera/color/image_raw). Never touches serial/arm.
Self-heals dead FastDDS subscriptions: exits process if no new color frame for 6s so systemd starts a clean process.
NEVER sends stale cached JPEG (>1.5s old) to clients — prevents showing a frozen boot-time image.
"""
import asyncio
import json
import os
import signal
import sys
import threading
import time

import cv2
import numpy as np

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image
from websockets.asyncio.server import serve

PORT = int(os.environ.get("HD_STREAM_PORT", "9094"))
QUALITY = int(os.environ.get("HD_STREAM_QUALITY", "92"))
TOPIC = "/camera/color/image_raw"
FRESH_SEND_SEC = 1.5

latest = {"seq": 0, "jpg": None, "ts": 0.0, "w": 640, "h": 480}
lock = threading.Lock()
stop_flag = {"s": False}

_SESSION_GEN = [0]


def _make_ros_session():
    _SESSION_GEN[0] += 1
    gen = _SESSION_GEN[0]
    ctx = Context()
    try:
        rclpy.init(args=None, context=ctx, signal_handler_options=SignalHandlerOptions.NO)
    except TypeError:
        rclpy.init(args=None, context=ctx)
    node = rclpy.create_node("spark_hd_stream_node_g%d" % gen, context=ctx)
    executor = SingleThreadedExecutor(context=ctx)
    executor.add_node(node)

    def cb_img(m):
        try:
            arr = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
            bgr = arr if m.encoding == "bgr8" else arr[:, :, ::-1]
            ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), QUALITY])
            if not ok:
                return
            data = buf.tobytes()
            with lock:
                latest["seq"] += 1
                latest["jpg"] = data
                latest["ts"] = time.time()
                latest["w"] = int(m.width)
                latest["h"] = int(m.height)
        except Exception as e:
            print("HD_ENCODE_ERR:", repr(e), flush=True)

    node.create_subscription(Image, TOPIC, cb_img, qos_profile_sensor_data)
    return {"ctx": ctx, "node": node, "executor": executor}


def ros_loop():
    sess = _make_ros_session()
    err_n = 0
    last_seq = 0
    last_change_ts = time.time()
    while not stop_flag["s"]:
        try:
            sess["executor"].spin_once(timeout_sec=0.1)
        except Exception as e:
            err_n += 1
            if err_n <= 10 or err_n % 50 == 0:
                print("HD_ROS_SPIN_ERR n=%d %s" % (err_n, str(e)[:160]), flush=True)
            time.sleep(0.2)
        with lock:
            cur_seq = latest["seq"]
        now_t = time.time()
        if cur_seq != last_seq:
            last_seq = cur_seq
            last_change_ts = now_t
            continue
        # In-process Context recreation on this NUC's FastDDS permanently loses message delivery
        # (measured 432 consecutive failed rebuilds in this process). Exit and let systemd restart clean.
        if now_t - last_change_ts > 6.0:
            print("HD_EXIT_FOR_SYSTEMD_RESTART reason=no_frames_for_6s", flush=True)
            sys.stdout.flush()
            sys.stderr.flush()
            os._exit(1)


def on_sigterm(signum, frame):
    stop_flag["s"] = True
    print("HD_STREAM_SIGTERM clean exit", flush=True)
    sys.stdout.flush()
    os._exit(0)

signal.signal(signal.SIGTERM, on_sigterm)


async def client_sender(ws):
    """Send ONLY fresh JPEG frames (<1.5s old); never replay boot-time or stale cached frames."""
    last_sent = 0
    while not stop_flag["s"]:
        with lock:
            seq = latest["seq"]
            jpg = latest["jpg"]
            jts = latest["ts"]
        if jpg is None or seq == last_sent or (time.time() - jts) > FRESH_SEND_SEC:
            await asyncio.sleep(0.01)
            continue
        try:
            await asyncio.wait_for(ws.send(jpg), timeout=0.25)
            last_sent = seq
        except asyncio.TimeoutError:
            last_sent = seq
        except Exception:
            break


async def handler(ws):
    send_task = None
    try:
        await ws.send(json.dumps({"mode": "stream_info", "width": 640, "height": 480,
                                  "quality": QUALITY, "transport": "ws-binary-jpeg"}, ensure_ascii=False))
        send_task = asyncio.create_task(client_sender(ws))
        async for msg in ws:
            if isinstance(msg, str) and msg.strip().upper() == "PING":
                try:
                    await ws.send(json.dumps({"mode": "pong", "ts": time.time()}))
                except Exception:
                    break
    except Exception:
        pass
    finally:
        if send_task is not None:
            send_task.cancel()
            try:
                await send_task
            except Exception:
                pass


async def main():
    threading.Thread(target=ros_loop, name="hd-ros-executor", daemon=True).start()
    print(f"HD_STREAM_READY port={PORT} quality={QUALITY} topic={TOPIC} (fresh-only sender + 6s process-exit self-heal)", flush=True)
    async with serve(handler, "0.0.0.0", PORT, max_size=10 * 1024 * 1024, ping_interval=None):
        await asyncio.Future()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
    finally:
        stop_flag["s"] = True
        sys.stdout.flush()
        os._exit(0)
