#!/usr/bin/env python3
"""JSON-lines YOLOv8 inference worker for RoadsideStation.

Input: {"image": "<base64 JPEG>", "width": int, "height": int}
Output: {"detections": [{"class_id", "label", "confidence", "x1", "y1", "x2", "y2"}],
         "inference_fps": float, "counts": {label: count}}
Coordinates are normalized to [0, 1] relative to the transmitted image.
"""
from __future__ import annotations

import argparse
import base64
import contextlib
import json
import logging
import sys
import time

import cv2
import numpy as np
import torch
from ultralytics import YOLO

CLASSES = {0: "person", 1: "bicycle", 2: "car", 3: "motorcycle", 5: "bus", 7: "truck"}


def emit(payload: dict) -> None:
    sys.stdout.write(json.dumps(payload, ensure_ascii=False, separators=(",", ":")) + "\\n")
    sys.stdout.flush()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", default="yolov8n.pt")
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--conf", type=float, default=0.40)
    parser.add_argument("--device", default="auto", help="auto, cpu, or CUDA device index such as 0")
    args = parser.parse_args()

    logging.getLogger("ultralytics").setLevel(logging.ERROR)
    device = "0" if args.device == "auto" and torch.cuda.is_available() else (
        "cpu" if args.device == "auto" else args.device
    )
    try:
        # Keep library startup output off stdout: stdout is reserved for JSON-lines IPC.
        with contextlib.redirect_stdout(sys.stderr):
            model = YOLO(args.model)
            # Warm-up is intentionally omitted; first inference includes model startup overhead.
        emit({"status": "ready", "model": args.model, "device": device,
              "classes": list(CLASSES.values()), "imgsz": args.imgsz, "conf": args.conf})
    except Exception as exc:
        emit({"error": f"模型加载失败: {exc}"})
        return 2

    inference_fps = 0.0
    last_time = time.perf_counter()
    for line in sys.stdin:
        try:
            request = json.loads(line)
            if request.get("command") == "stop":
                break
            encoded = request.get("image", "")
            raw = base64.b64decode(encoded, validate=True)
            image_array = np.frombuffer(raw, dtype=np.uint8)
            frame = cv2.imdecode(image_array, cv2.IMREAD_COLOR)
            if frame is None:
                emit({"error": "JPEG 图像解码失败"})
                continue
            height, width = frame.shape[:2]
            started = time.perf_counter()
            with contextlib.redirect_stdout(sys.stderr):
                result = model.predict(frame, imgsz=args.imgsz, conf=args.conf,
                                       classes=list(CLASSES), device=device, verbose=False)[0]
            elapsed = max(time.perf_counter() - started, 1e-9)
            inference_fps = 1.0 / elapsed
            detections = []
            counts = {name: 0 for name in CLASSES.values()}
            if result.boxes is not None:
                boxes = result.boxes.xyxy.detach().cpu().numpy()
                class_ids = result.boxes.cls.detach().cpu().numpy().astype(int)
                confidences = result.boxes.conf.detach().cpu().numpy()
                for box, class_id, confidence in zip(boxes, class_ids, confidences):
                    if class_id not in CLASSES:
                        continue
                    x1, y1, x2, y2 = box.tolist()
                    label = CLASSES[class_id]
                    counts[label] += 1
                    detections.append({
                        "class_id": int(class_id), "label": label,
                        "confidence": float(confidence),
                        "x1": max(0.0, min(1.0, x1 / width)),
                        "y1": max(0.0, min(1.0, y1 / height)),
                        "x2": max(0.0, min(1.0, x2 / width)),
                        "y2": max(0.0, min(1.0, y2 / height)),
                    })
            emit({"detections": detections, "counts": counts,
                  "inference_fps": inference_fps, "device": device})
        except Exception as exc:
            emit({"error": str(exc)})

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
