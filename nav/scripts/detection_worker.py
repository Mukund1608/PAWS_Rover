"""Standalone YOLO detection worker for the PAWS Rover dashboard demo.

Connects to the dashboard (paws-dashboard/app.py) as a plain Socket.IO
client, receives the onboard camera frames the sim sends it (relayed by
the dashboard), runs YOLO on each one, and emits the result back as
detection_update -- which the dashboard then broadcasts to every
connected client, including the sim itself (for auto-triggering the
search interrupt -- see simulate_pet_rescue.py's detection_state
wiring).

Why this is its own process, and why frames are decoded with Pillow
instead of cv2: both were pinned down by directly reproducing a
segfault and narrowing it down through several rounds of isolated
testing. The actual root cause: **cv2.imencode/cv2.imdecode (OpenCV's
JPEG codec) followed by a torch model.predict() call, anywhere in the
same process, crashes on this machine** -- confirmed with zero
threading, zero Socket.IO, and zero pybullet involved, just a bare
encode+decode+predict in a plain script. Running YOLO inference in the
more "obvious" places all failed for exactly this reason:
  - in the sim's own process: it calls cv2.imencode (nav/scripts/
    simulate_pet_rescue.py's emit_dashboard_frame) to stream frames to
    the dashboard, so any predict() call afterward in that same process
    crashes.
  - in the dashboard's own process (paws-dashboard/app.py): decoding an
    incoming frame with cv2.imdecode before running analyze_frame's
    predict() call crashes the same way.
Neither threading nor Socket.IO nor import order turned out to matter
(all were tried and ruled out first) -- the fix is simply: never let
cv2's JPEG codec and torch share a process. This worker decodes with
Pillow (Image.open, a completely different native codec) instead of
cv2.imdecode, which sidesteps the conflict entirely, and never calls
cv2.imencode itself. It's kept as its own process anyway (rather than
folded into the dashboard) so a crash here can't take the dashboard
server down too.

Usage:
    conda run -n paws_sim3d python scripts/detection_worker.py --dashboard-url http://127.0.0.1:5001
"""

import argparse
import base64
import io
import os
import queue
import threading

import numpy as np
import socketio
import torch
from PIL import Image

torch.set_num_threads(1)  # required on this machine (native BLAS/OpenMP thread-pool conflict, see feasibility testing)
from ultralytics import YOLO  # noqa: E402

NAV_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_MODEL_PATH = os.path.join(os.path.dirname(NAV_DIR), "paws-dashboard", "yolov8n.pt")
YOLO_CONF_THRESHOLD = 0.35  # matches Samantha's own analyze_frame threshold
YOLO_CLASSES = {"dog", "cat"}


def detect_animal(model, frame_bgr):
    """Run YOLO on a frame, return the strongest dog/cat detection (or
    "no detection"). Shape is the dashboard's original detection_update
    fields (detected/animal/confidence/inference_ms) plus bounding-box
    fields (offset_x_px/bbox_width_px/bbox_height_px/image_width_px/
    image_height_px) matching paws_nav/visual_servo.py's Detection
    dataclass -- added so the sim can steer toward the box (camera-based
    maneuvering), not just trigger off "something was detected".
    """
    import time
    start = time.time()
    results = model.predict(source=frame_bgr, verbose=False, conf=YOLO_CONF_THRESHOLD)
    inference_ms = (time.time() - start) * 1000
    image_height_px, image_width_px = frame_bgr.shape[:2]

    best = None
    for result in results:
        if result.boxes is None:
            continue
        for box in result.boxes:
            class_id = int(box.cls[0].item())
            name = model.names[class_id]
            if name not in YOLO_CLASSES:
                continue
            confidence = float(box.conf[0].item())
            if best is None or confidence > best["confidence"]:
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                best = {"animal": name, "confidence": confidence, "bbox": (x1, y1, x2, y2)}

    if best is None:
        return {
            "detected": False, "animal": None, "confidence": 0.0, "inference_ms": round(inference_ms, 1),
            "offset_x_px": None, "bbox_width_px": None, "bbox_height_px": None,
            "image_width_px": image_width_px, "image_height_px": image_height_px,
        }
    x1, y1, x2, y2 = best["bbox"]
    bbox_center_x = (x1 + x2) / 2.0
    return {
        "detected": True, "animal": best["animal"],
        "confidence": round(best["confidence"] * 100, 1), "inference_ms": round(inference_ms, 1),
        # positive = target is right of image center, matching
        # visual_servo.Detection's documented convention
        "offset_x_px": bbox_center_x - (image_width_px / 2.0),
        "bbox_width_px": x2 - x1, "bbox_height_px": y2 - y1,
        "image_width_px": image_width_px, "image_height_px": image_height_px,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dashboard-url", default="http://127.0.0.1:5001")
    parser.add_argument("--model-path", default=DEFAULT_MODEL_PATH)
    args = parser.parse_args()

    sio = socketio.Client()

    @sio.event
    def connect():
        print(f"Connected to dashboard at {args.dashboard_url}")

    @sio.event
    def disconnect():
        print("Disconnected from dashboard.")

    # maxsize=1: only the latest frame matters here (this is live
    # detection, not a job queue) -- if predict() falls behind the
    # frame-arrival rate, drop stale frames rather than backing up.
    frame_queue = queue.Queue(maxsize=1)

    @sio.on("onboard_frame")
    def on_frame(data):
        # Pillow decode, not cv2.imdecode -- see module docstring for why.
        try:
            jpg_bytes = base64.b64decode(data["jpg"])
            image = Image.open(io.BytesIO(jpg_bytes)).convert("RGB")
            frame = np.array(image)[:, :, ::-1]  # RGB -> BGR to match the model's expected channel order
            try:
                frame_queue.get_nowait()
            except queue.Empty:
                pass
            frame_queue.put_nowait(frame)
        except Exception as e:
            print(f"Frame decode error: {e}")

    sio.connect(args.dashboard_url, wait_timeout=10)
    threading.Thread(target=sio.wait, daemon=True).start()

    model = YOLO(args.model_path)
    print(f"Loaded YOLO model from {args.model_path}")

    print("Waiting for onboard frames from the sim...")
    while True:
        frame = frame_queue.get()
        try:
            detection = detect_animal(model, frame)
        except Exception as e:
            # A single bad frame must not kill the whole loop -- this
            # used to only wrap the emit() call below, so an exception
            # here would silently take down the entire process, leaving
            # the dashboard frozen on its last value with no visible
            # error anywhere.
            print(f"Detection error: {e}")
            continue
        try:
            sio.emit("detection_update", detection)
        except Exception as e:
            print(f"Emit error: {e}")


if __name__ == "__main__":
    main()
