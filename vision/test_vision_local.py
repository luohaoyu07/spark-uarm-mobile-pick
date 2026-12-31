#!/usr/bin/env python3
"""Standalone YOLOv5-Lite weight test without ROS2 (uses lite_loader.py + bundled weights).

Examples:
  python3 vision/test_vision_local.py --self-test
  python3 vision/test_vision_local.py --image path/to/photo.jpg --conf 0.35
"""
import argparse
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from lite_loader import load_lite_model, infer_bgr  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", help="Path to input image")
    ap.add_argument("--weights", default=os.path.join(HERE, "best.pt"))
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--self-test", action="store_true", help="Run inference on a synthetic image and check pipeline output format")
    args = ap.parse_args()

    model, names = load_lite_model(args.weights)
    print("Model loaded OK, classes:", names)
    assert names is not None

    if args.self_test:
        img = np.zeros((480, 640, 3), dtype=np.uint8)
        img[:] = (60, 90, 120)
        # Draw geometric blobs just to exercise pipeline (no class assertion on random shapes)
        cv2.circle(img, (200, 240), 50, (30, 180, 220), -1)
        cv2.rectangle(img, (400, 180), (500, 300), (180, 220, 60), -1)
    else:
        if not args.image or not os.path.exists(args.image):
            print("Provide --image or --self-test")
            sys.exit(2)
        img = cv2.imread(args.image)
        assert img is not None, f"Failed to read {args.image}"

    dets = infer_bgr(model, names, img, conf_thres=args.conf)
    assert isinstance(dets, list)
    for d in dets:
        assert all(k in d for k in ("cls_id", "name", "conf", "x1", "y1", "x2", "y2", "cx", "cy")), d
        assert 0 <= d["x1"] <= d["x2"] <= img.shape[1] and 0 <= d["y1"] <= d["y2"] <= img.shape[0], d
    print(f"Inference OK: {len(dets)} detections on {img.shape[1]}x{img.shape[0]} image")
    for d in dets:
        print(" ", d)
    print("PASS vision standalone test")


if __name__ == "__main__":
    main()
