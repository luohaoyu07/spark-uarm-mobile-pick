#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ExecStartPre helper: block until camera color topic actually delivers a real frame (max 30s), then exit.
Prevents C++ subscribers (web_video_server) from starting before camera publisher exists (FastDDS race).
Never touches serial/arm. Exits 0 on frame received; exits 0 after 30s timeout (never blocks boot forever).
"""
import os
import sys
import time

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image


def try_once(budget_sec):
    ctx = Context()
    got = []
    try:
        rclpy.init(args=None, context=ctx, signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node("wait_cam_rgb_" + str(int(time.time() * 1000))[-6:], context=ctx)
        ex = SingleThreadedExecutor(context=ctx)
        ex.add_node(node)
        node.create_subscription(Image, "/camera/color/image_raw", lambda m: got.append(1), qos_profile_sensor_data)
        t0 = time.time()
        while time.time() - t0 < budget_sec and not got:
            ex.spin_once(timeout_sec=0.1)
        try:
            ex.remove_node(node)
            node.destroy_node()
            ex.shutdown(timeout_sec=0.3)
            ctx.shutdown()
        except Exception:
            pass
        return bool(got)
    except Exception:
        try:
            ctx.shutdown()
        except Exception:
            pass
        return False


deadline = time.time() + 30.0
while time.time() < deadline:
    if try_once(2.0):
        print("WAIT_CAMERA_RGB: camera frame received, proceeding.", flush=True)
        sys.stdout.flush()
        os._exit(0)
    time.sleep(0.5)
print("WAIT_CAMERA_RGB: 30s timeout reached, proceeding anyway.", flush=True)
sys.stdout.flush()
os._exit(0)
