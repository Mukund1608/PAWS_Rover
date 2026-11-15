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

Usage (sim frames, via the dashboard relay -- for the PyBullet demo):
    conda run -n paws_sim3d python scripts/detection_worker.py --dashboard-url http://127.0.0.1:5001

Usage (real rover, CSI Pi Camera Module 3 -- no dashboard required to detect):
    python scripts/detection_worker.py --picamera

Usage (dev-machine fallback, USB webcam, no Pi needed):
    python scripts/detection_worker.py --camera-index 0

`--picamera`/`--camera-index` are the fix for the real-hardware gap
noted in CHECKPOINT.md: without them, this worker can only ever receive
frames the sim pushes to it over Socket.IO via the dashboard, so
detection silently does nothing if the dashboard isn't up. With either
flag, the worker instead grabs frames directly off a camera in its own
loop -- the dashboard becomes optional (only used to publish results
for the operator UI, if reachable), not a hard dependency to detect at
all.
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
from detector_backends import YOLO  # noqa: E402  (drop-in for ultralytics' YOLO; the Hailo AI HAT when PAWS_BACKEND asks for it)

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


def open_picamera(resolution=(1280, 720)):
    """Open the rover's real camera -- a Pi Camera Module 3 on the CSI
    ribbon port (confirmed by the hardware team). Uses `picamera2`, the
    current standard library for CSI cameras on the Pi (replaces the
    older `picamera`/`raspistill` stack).

    720p was mentioned as a working resolution -- actual sustained FPS
    at this resolution hasn't been measured yet on this specific unit;
    benchmark it against the 10 FPS floor / 15-25 FPS target before
    relying on it for the live demo.
    """
    from picamera2 import Picamera2
    picam2 = Picamera2()
    config = picam2.create_video_configuration(main={"size": resolution, "format": "RGB888"})
    picam2.configure(config)
    picam2.start()
    return picam2


def capture_picamera_frame(picam2):
    """Grab one frame from the CSI Pi camera. detect_animal (and the
    model) expect BGR, same convention as every other frame source in
    this codebase (cv2, the sim's onboard render).

    picamera2's "RGB888" format (what open_picamera configures) is
    documented as B,G,R-ordered in memory despite the name, so the array
    is already what the model wants -- no channel flip. (This used to flip
    it, which handed the model red/blue-swapped images.) If detections
    look wrong, check colours with obstacle_demo.py's live view.
    """
    return picam2.capture_array()


def open_usb_camera(camera_index):
    """Dev-machine fallback -- a USB/UVC webcam via cv2.VideoCapture.
    Not the real rover camera (that's the CSI Pi Camera Module 3, see
    open_picamera above) -- useful for testing this worker's detection
    logic on a laptop without needing the Pi hardware at all.
    """
    import cv2
    cap = cv2.VideoCapture(camera_index)
    if not cap.isOpened():
        raise RuntimeError(f"Could not open camera index {camera_index}")
    return cap


def capture_usb_camera_frame(cap):
    ok, frame_bgr = cap.read()
    if not ok:
        raise RuntimeError("Failed to read a frame from the camera")
    return frame_bgr


def run_camera_loop(model, sio, camera_index=None):
    """Detection loop reading directly from a local camera -- no
    dependency on the sim or the dashboard being up to actually detect.
    If `sio` is connected, results are still published for the operator
    dashboard; if not, detections just print locally.

    Uses the real CSI Pi camera by default (camera_index=None); pass a
    USB camera index instead for dev-machine testing off the Pi.
    """
    if camera_index is None:
        camera = open_picamera()
        capture_fn = capture_picamera_frame
        print("Reading frames from the CSI Pi Camera Module 3 (Ctrl+C to stop)...")
    else:
        camera = open_usb_camera(camera_index)
        capture_fn = capture_usb_camera_frame
        print(f"Reading frames from USB camera index {camera_index} (dev-machine fallback, Ctrl+C to stop)...")

    try:
        while True:
            frame = capture_fn(camera)
            try:
                detection = detect_animal(model, frame)
            except Exception as e:
                print(f"Detection error: {e}")
                continue
            print(detection)
            if sio is not None:
                try:
                    sio.emit("detection_update", detection)
                except Exception as e:
                    print(f"Emit error ({e}) -- continuing without the dashboard")
    finally:
        if camera_index is None:
            camera.stop()
        else:
            camera.release()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dashboard-url", default="http://127.0.0.1:5001")
    parser.add_argument("--model-path", default=DEFAULT_MODEL_PATH)
    parser.add_argument(
        "--picamera", action="store_true",
        help="Read frames directly from the rover's real CSI camera (Pi Camera Module 3) "
             "instead of waiting on the sim/dashboard to push them. The dashboard "
             "connection becomes optional (best-effort) in this mode. Use this on the Pi.",
    )
    parser.add_argument(
        "--camera-index", type=int, default=None,
        help="Dev-machine fallback: read frames from this USB/UVC webcam index instead of "
             "the CSI Pi camera -- for testing detection logic off the Pi. Ignored if "
             "--picamera is also passed.",
    )
    args = parser.parse_args()

    if args.picamera or args.camera_index is not None:
        model = YOLO(args.model_path)
        print(f"Loaded YOLO model from {args.model_path}")
        sio = socketio.Client()
        try:
            sio.connect(args.dashboard_url, wait_timeout=5)
            print(f"Connected to dashboard at {args.dashboard_url} (optional in camera mode)")
        except Exception as e:
            print(f"Dashboard not reachable ({e}) -- continuing without it, camera mode doesn't need it")
            sio = None
        camera_index = None if args.picamera else args.camera_index
        run_camera_loop(model, sio, camera_index=camera_index)
        return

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
