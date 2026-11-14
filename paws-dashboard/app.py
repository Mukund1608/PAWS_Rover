from __future__ import annotations

import atexit
import os
import random
import threading
import time
from typing import Any

import cv2
import torch
from flask import Flask, Response, render_template, request
from flask_socketio import SocketIO
from ultralytics import YOLO

# Required on this machine -- without it, any model.predict() call
# segfaults (confirmed via direct testing: crashes even on a bare random
# frame, unrelated to the sim/pybullet). Likely a native BLAS/OpenMP
# thread-pool conflict common with bundled macOS torch CPU builds; this
# workaround fully resolved it. See nav/scripts/simulate_pet_rescue.py's
# load_yolo_model() for the same fix on the sim side, where detection
# actually runs now -- set here too as a safety net in case this
# process's own webcam+YOLO path (analyze_frame/generate_camera_frames)
# ever executes, e.g. if a real camera is available on presentation night.
torch.set_num_threads(1)

app = Flask(__name__)

socketio = SocketIO(
    app,
    cors_allowed_origins="*",
    async_mode="threading",
)

# YOLO downloads yolov8n.pt automatically the first time it runs.
model = YOLO("yolov8n.pt")

# 0 normally means the laptop's built-in webcam.
camera = cv2.VideoCapture(0)

# Try a Windows-specific camera backend if the normal camera fails.
if not camera.isOpened():
    camera.release()
    camera = cv2.VideoCapture(0, cv2.CAP_DSHOW)

camera_lock = threading.Lock()

latest_detection: dict[str, Any] = {
    "detected": False,
    "animal": None,
    "confidence": 0.0,
    "inference_ms": 0.0,
}

mission_state = "SEARCHING"
consecutive_detections = 0
background_started = False

# simulated_rover_worker is Samantha's original standalone-demo data source
# (random GPS/telemetry). Off by default now that the PAWS sim can connect
# as a real Socket.IO client and emit real values -- running both at once
# would fight over the same fields. Set PAWS_FAKE_TELEMETRY=1 to restore
# the original standalone behavior (e.g. to demo the dashboard UI alone,
# with no sim running).
ENABLE_FAKE_TELEMETRY = os.environ.get("PAWS_FAKE_TELEMETRY") == "1"


@app.route("/")
def dashboard() -> str:
    """Display the main PAWS Rover dashboard."""
    return render_template("index.html")


def analyze_frame(frame):
    """
    Run YOLO on a camera frame.

    Returns:
        annotated_frame: The frame with YOLO boxes drawn.
        detection: Information about the strongest dog/cat detection.
    """
    start_time = time.perf_counter()

    results = model.predict(
        source=frame,
        verbose=False,
        conf=0.35,
    )

    inference_ms = (time.perf_counter() - start_time) * 1000

    best_detection = None

    for result in results:
        if result.boxes is None:
            continue

        for box in result.boxes:
            class_id = int(box.cls[0].item())
            object_name = model.names[class_id]
            confidence = float(box.conf[0].item())

            if object_name not in {"dog", "cat"}:
                continue

            if (
                best_detection is None
                or confidence > best_detection["confidence"]
            ):
                best_detection = {
                    "animal": object_name,
                    "confidence": confidence,
                }

    if best_detection is None:
        detection = {
            "detected": False,
            "animal": None,
            "confidence": 0.0,
            "inference_ms": round(inference_ms, 1),
        }
    else:
        detection = {
            "detected": True,
            "animal": best_detection["animal"],
            "confidence": round(
                best_detection["confidence"] * 100,
                1,
            ),
            "inference_ms": round(inference_ms, 1),
        }

    annotated_frame = results[0].plot()

    return annotated_frame, detection


def update_mission_state(detection: dict[str, Any]) -> None:
    """
    Update the demonstration finite-state machine.

    A dog or cat must be detected in several consecutive frames before
    the rover changes from SEARCHING to APPROACHING.
    """
    global mission_state
    global consecutive_detections

    if detection["detected"] and detection["confidence"] >= 55:
        consecutive_detections += 1
    else:
        consecutive_detections = max(0, consecutive_detections - 1)

    if mission_state == "SEARCHING" and consecutive_detections >= 3:
        mission_state = "APPROACHING"

        socketio.emit(
            "mission_event",
            {
                "message": (
                    f'{detection["animal"].title()} detected. '
                    "Approaching target."
                )
            },
        )

    if (
        mission_state == "APPROACHING"
        and consecutive_detections == 0
    ):
        mission_state = "SEARCHING"

        socketio.emit(
            "mission_event",
            {
                "message": (
                    "Animal is no longer visible. Resuming search."
                )
            },
        )

    socketio.emit(
        "mission_update",
        {
            "state": mission_state,
        },
    )


def generate_camera_frames():
    """Generate an MJPEG video stream for the browser."""
    global latest_detection

    while True:
        with camera_lock:
            success, frame = camera.read()

        if not success:
            error_frame = create_camera_error_frame(
                "Camera unavailable"
            )

            encoded, buffer = cv2.imencode(
                ".jpg",
                error_frame,
            )

            if encoded:
                yield (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n\r\n"
                    + buffer.tobytes()
                    + b"\r\n"
                )

            time.sleep(1)
            continue

        # Reduce size to improve laptop performance.
        frame = cv2.resize(frame, (640, 480))

        try:
            annotated_frame, detection = analyze_frame(frame)
            latest_detection = detection

            socketio.emit(
                "detection_update",
                latest_detection,
            )

            update_mission_state(latest_detection)

        except Exception as error:
            print(f"YOLO processing error: {error}")

            annotated_frame = frame

            latest_detection = {
                "detected": False,
                "animal": None,
                "confidence": 0.0,
                "inference_ms": 0.0,
            }

        encoded, buffer = cv2.imencode(
            ".jpg",
            annotated_frame,
            [int(cv2.IMWRITE_JPEG_QUALITY), 80],
        )

        if not encoded:
            continue

        yield (
            b"--frame\r\n"
            b"Content-Type: image/jpeg\r\n\r\n"
            + buffer.tobytes()
            + b"\r\n"
        )


def create_camera_error_frame(message: str):
    """Create a placeholder image when the webcam is unavailable."""
    import numpy as np

    frame = np.zeros((480, 640, 3), dtype=np.uint8)

    cv2.putText(
        frame,
        message,
        (160, 230),
        cv2.FONT_HERSHEY_SIMPLEX,
        1,
        (255, 255, 255),
        2,
    )

    cv2.putText(
        frame,
        "Check camera permissions and restart.",
        (90, 280),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (200, 200, 200),
        1,
    )

    return frame


@app.route("/video_feed")
def video_feed() -> Response:
    """Provide the live webcam and YOLO stream."""
    return Response(
        generate_camera_frames(),
        mimetype=(
            "multipart/x-mixed-replace; "
            "boundary=frame"
        ),
    )


def simulated_rover_worker() -> None:
    """
    Send simulated rover values to the dashboard.

    Replace this worker with real GPS and sensor code when the
    Raspberry Pi becomes available.
    """
    latitude = 42.3868
    longitude = -72.5301

    battery = 82.0
    water_ml = 150

    while True:
        latitude += random.uniform(-0.000025, 0.000025)
        longitude += random.uniform(-0.000025, 0.000025)

        battery = max(
            0,
            battery - random.uniform(0.002, 0.02),
        )

        temperature = round(
            random.uniform(32.0, 36.0),
            1,
        )

        signal = random.randint(68, 96)
        speed = round(random.uniform(0.2, 1.5), 2)
        ultrasonic = round(random.uniform(0.3, 2.0), 2)
        ambient_light = random.randint(30, 100)

        if latest_detection["detected"]:
            distress_score = random.randint(1, 5)
            fusion_confidence = min(
                99,
                int(latest_detection["confidence"])
                + random.randint(0, 8),
            )
        else:
            distress_score = random.randint(0, 2)
            fusion_confidence = random.randint(10, 35)

        socketio.emit(
            "gps_update",
            {
                "latitude": latitude,
                "longitude": longitude,
                "satellites": random.randint(5, 10),
                "hdop": round(
                    random.uniform(0.7, 1.5),
                    1,
                ),
            },
        )

        socketio.emit(
            "telemetry_update",
            {
                "battery": round(battery, 1),
                "speed": speed,
                "signal": signal,
                "temperature": temperature,
                "ultrasonic": ultrasonic,
                "ambient_light": ambient_light,
                "water_ml": water_ml,
                "distress_score": distress_score,
                "fusion_confidence": fusion_confidence,
            },
        )

        socketio.sleep(1)


@socketio.on("connect")
def handle_connection() -> None:
    """Respond whenever a browser connects to the server."""
    global background_started

    print("Dashboard connected")

    if not background_started:
        background_started = True
        if ENABLE_FAKE_TELEMETRY:
            socketio.start_background_task(
                simulated_rover_worker
            )

    socketio.emit(
        "mission_update",
        {
            "state": mission_state,
        },
    )


# The PAWS sim connects as a Socket.IO client (see nav/scripts/
# simulate_pet_rescue.py's --dashboard-url) and emits these same event
# names -- but a client emit() only reaches server-side handlers, it does
# NOT automatically reach other connected clients (browsers). These
# handlers are the relay: receive real telemetry from the sim client,
# then broadcast it back out to every browser, the same way
# simulated_rover_worker did with fake data. skip_sid excludes the sim
# client itself from the broadcast, since it has no listener for these.
@socketio.on("gps_update")
def handle_gps_update_from_sim(data: dict[str, Any]) -> None:
    socketio.emit("gps_update", data, skip_sid=request.sid)


@socketio.on("telemetry_update")
def handle_telemetry_update_from_sim(data: dict[str, Any]) -> None:
    socketio.emit("telemetry_update", data, skip_sid=request.sid)


@socketio.on("mission_update")
def handle_mission_update_from_sim(data: dict[str, Any]) -> None:
    global mission_state
    mission_state = str(data.get("state", mission_state))
    socketio.emit("mission_update", data, skip_sid=request.sid)


@socketio.on("mission_event")
def handle_mission_event_from_sim(data: dict[str, Any]) -> None:
    socketio.emit("mission_event", data, skip_sid=request.sid)


# Onboard camera frames pushed from the sim, base64-encoded JPEG. Same
# relay pattern as the telemetry handlers above.
#
# Detection does NOT run here or in the sim's own process -- both were
# tried and both reliably segfault on this machine (confirmed via direct
# testing): the sim's process crashes once its live cv2 windows are
# involved, and this process crashes the first time model.predict() runs
# from a Flask-SocketIO request-handler thread, even with
# torch.set_num_threads(1) and even pre-warmed on the main thread first.
# Detection instead runs in nav/scripts/detection_worker.py, a fully
# standalone process (no Flask, no pybullet, no GUI windows) that
# connects here as a plain Socket.IO client -- the one shape that never
# crashed in testing. It receives this same relayed onboard_frame and
# emits detection_update back, handled below.
@socketio.on("onboard_frame")
def handle_onboard_frame_from_sim(data: dict[str, Any]) -> None:
    socketio.emit("onboard_frame", data, skip_sid=request.sid)


# From detection_worker.py. Broadcast to *everyone*, deliberately
# including the sim (no skip_sid) -- the sim listens for this to decide
# whether to auto-trigger the search interrupt (see run_live's
# detection_state/dashboard_sio.on wiring in simulate_pet_rescue.py).
@socketio.on("detection_update")
def handle_detection_update(data: dict[str, Any]) -> None:
    socketio.emit("detection_update", data)


@socketio.on("manual_command")
def handle_manual_command(data: dict[str, Any]) -> None:
    """
    Receive manual-control commands from a browser and relay them to the
    sim (broadcast, same relay pattern as everything else in this file --
    the sim connects as a Socket.IO client and listens for this event;
    see simulate_pet_rescue.py's manual_control/dashboard_sio.on wiring).

    No motors are controlled by *this* laptop-prototype process itself --
    it's a pure relay. The sim is what actually moves the rover.
    """
    command = str(data.get("command", "")).upper()

    allowed_commands = {
        "FORWARD",
        "BACKWARD",
        "LEFT",
        "RIGHT",
        "STOP",
        "RETURN_HOME",
        "EMERGENCY_STOP",
    }

    if command not in allowed_commands:
        return

    print(f"Manual command received: {command}")

    socketio.emit("manual_command", {"command": command})

    socketio.emit(
        "command_confirmation",
        {
            "command": command,
        },
    )


def release_camera() -> None:
    """Release the webcam when the program closes."""
    if camera.isOpened():
        camera.release()


atexit.register(release_camera)


if __name__ == "__main__":
    socketio.run(
        app,
        host="127.0.0.1",
        port=5001,
        debug=False,
        allow_unsafe_werkzeug=True,
    )