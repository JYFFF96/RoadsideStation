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
    sys.stdout.write(json.dumps(payload, ensure_ascii=False, separators=(",", ":")))
    sys.stdout.write(chr(10))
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
    # Track state is internal. The UI only renders estimated pixel speed.
    # id -> (bottom_center_x, bottom_center_y, timestamp_s, smoothed_px_per_s)
    track_state = {}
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
            # Use capture-side timestamps to avoid including variable inference latency
            # in the target velocity calculation. Keep original pixel dimensions.
            timestamp_s = float(request.get("timestamp_ms", time.time() * 1000)) / 1000.0
            source_width = max(1, int(request.get("source_width", width)))
            source_height = max(1, int(request.get("source_height", height)))
            started = time.perf_counter()
            with contextlib.redirect_stdout(sys.stderr):
                result = model.track(frame, imgsz=args.imgsz, conf=args.conf,
                                     classes=list(CLASSES), device=device,
                                     tracker="bytetrack.yaml", persist=True,
                                     verbose=False)[0]
            elapsed = max(time.perf_counter() - started, 1e-9)
            inference_fps = 1.0 / elapsed
            detections = []
            counts = {name: 0 for name in CLASSES.values()}
            if result.boxes is not None:
                boxes = result.boxes.xyxy.detach().cpu().numpy()
                class_ids = result.boxes.cls.detach().cpu().numpy().astype(int)
                confidences = result.boxes.conf.detach().cpu().numpy()
                track_ids = (
                    result.boxes.id.detach().cpu().numpy().astype(int)
                    if result.boxes.id is not None else []
                )
                for index, (box, class_id, confidence) in enumerate(
                    zip(boxes, class_ids, confidences)
                ):
                    if class_id not in CLASSES:
                        continue
                    x1, y1, x2, y2 = box.tolist()
                    label = CLASSES[class_id]
                    counts[label] += 1
                    speed_px_s = None
                    if index < len(track_ids):
                        track_id = int(track_ids[index])
                        # Use the bottom-center as an approximate road contact point.
                        x_px = (x1 + x2) * 0.5 * (source_width / width)
                        y_px = y2 * (source_height / height)
                        previous = track_state.get(track_id)
                        if previous is not None:
                            old_x, old_y, old_t, old_speed = previous
                            dt = timestamp_s - old_t
                            if 0.05 <= dt <= 2.0:
                                measured = float(np.hypot(x_px - old_x, y_px - old_y) / dt)
                                # EMA reduces jitter from fluctuating bounding boxes.
                                speed_px_s = measured if old_speed is None else (
                                    old_speed * 0.65 + measured * 0.35
                                )
                        track_state[track_id] = (x_px, y_px, timestamp_s, speed_px_s)
                    detections.append({
                        "class_id": int(class_id), "label": label,
                        "confidence": float(confidence),
                        "speed_px_s": round(speed_px_s, 1) if speed_px_s is not None else None,
                        "x1": max(0.0, min(1.0, x1 / width)),
                        "y1": max(0.0, min(1.0, y1 / height)),
                        "x2": max(0.0, min(1.0, x2 / width)),
                        "y2": max(0.0, min(1.0, y2 / height)),
                    })
            # Prune tracks lost for several seconds to avoid indefinite state growth.
            track_state = {
                key: value for key, value in track_state.items()
                if 0.0 <= timestamp_s - value[2] <= 3.0
            }
            emit({"detections": detections, "counts": counts,
                  "inference_fps": inference_fps, "device": device})
        except Exception as exc:
            emit({"error": str(exc)})

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
