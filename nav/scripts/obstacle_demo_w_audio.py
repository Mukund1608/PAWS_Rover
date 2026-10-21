"""Camera pet + obstacle detection with obstacle avoidance. Run ON THE ROVER.

One process owns the camera, runs the COCO YOLO model once per frame,
splits the results into pets (dog/cat) and obstacles (chairs, tables,
people, ...), decides a throttle/steering command with
paws_nav.obstacle_avoidance, and -- only with --drive -- sends it to the
ESP32. It also serves an annotated live view over HTTP so the demo can be
watched from a laptop browser.

The camera can only be opened by one process at a time: stop the team
interface (or anything else holding the camera) before running this.

Default is a DRY RUN: detections and decisions are shown but no motor
command is ever sent (the ESP32 doesn't even need to be connected). Add
--drive to actually move the rover. See nav/OBSTACLE_DEMO.md.

Blind spots, read before driving: the model only knows COCO classes. It
will NOT see walls, boxes, cones, trees, rocks or anything else outside
the obstacle list, and the rover will drive straight into them. There is
no ultrasonic sensor yet.

Usage:
    python scripts/obstacle_demo.py                 # dry run, live view on :8081
    python scripts/obstacle_demo.py --drive         # drive for real
    python scripts/obstacle_demo.py --image photo.jpg   # one image, no camera
"""

import argparse
import io
import os
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import torch
from PIL import Image, ImageDraw, ImageFont

NAV_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, NAV_DIR)

#audio (note: needs folder audio_models)
import paws_audio_model
from audio_processing import audio_capture
AUDIO_ANALYSIS_INTERVAL = 1.0 # Could be changed, default is 1.0 second in between every analysis

# The 1-thread cap is a workaround for the Intel Mac this was developed on
# (native BLAS/OpenMP conflict); the Pi has no such problem and needs all
# four cores. Override with PAWS_TORCH_THREADS.
torch.set_num_threads(int(os.environ.get("PAWS_TORCH_THREADS", 1 if sys.platform == "darwin" else (os.cpu_count() or 1))))
from detector_backends import YOLO  # noqa: E402  (drop-in for ultralytics' YOLO; the Hailo AI HAT when PAWS_BACKEND asks for it)

from paws_nav.obstacle_avoidance import (  # noqa: E402
    AvoidanceCommand,
    AvoidanceParams,
    ObstacleAvoider,
    bbox_to_obstacle,
)

DEFAULT_MODEL_PATH = os.path.join(os.path.dirname(NAV_DIR), "paws-dashboard", "yolov8n.pt")
PET_CLASSES = {"dog", "cat"}
DEFAULT_OBSTACLE_CLASSES = (
    "chair,couch,bench,dining table,potted plant,bed,person,backpack,suitcase,"
    "bicycle,motorcycle,car,truck,bus,fire hydrant,parking meter"
)
STATE_COLOURS = {
    "CLEAR": (60, 220, 90),
    "AVOIDING": (255, 200, 0),
    "STOP": (255, 70, 70),
    "PET FOUND": (90, 170, 255),
}


# ---------------------------------------------------------------- cameras

class PiCamera:
    """The rover's CSI Pi Camera Module 3, via picamera2."""

    def __init__(self):
        from picamera2 import Picamera2

        self._cam = Picamera2()
        self._cam.configure(self._cam.create_video_configuration(main={"size": (1280, 720), "format": "RGB888"}))
        self._cam.start()

    def read(self):
        # picamera2's "RGB888" arrays are B,G,R ordered, which is the
        # order YOLO/ultralytics expects. If the live view shows red things
        # as blue, run with --swap-rb.
        return self._cam.capture_array()

    def close(self):
        self._cam.stop()
        self._cam.close()


class UsbCamera:
    """Dev-machine fallback (cv2 returns BGR)."""

    def __init__(self, index, warmup_s=10.0):
        import cv2

        self._cap = cv2.VideoCapture(index)
        if not self._cap.isOpened():
            raise RuntimeError(f"Could not open camera index {index}")
        # Opening succeeds before frames flow: a Continuity Camera (iPhone)
        # and some webcams need several seconds to start streaming.
        print(f"Camera {index} opened, waiting for it to start streaming...")
        deadline = time.time() + warmup_s
        while time.time() < deadline:
            ok, frame = self._cap.read()
            if ok and frame is not None:
                print("Camera streaming.")
                return
            time.sleep(0.2)
        self._cap.release()
        raise RuntimeError(f"Camera {index} opened but produced no frames within {warmup_s:.0f}s")

    def read(self):
        for _ in range(10):  # ride out brief dropouts instead of crashing
            ok, frame = self._cap.read()
            if ok and frame is not None:
                return frame
            time.sleep(0.05)
        raise RuntimeError("Failed to read a frame from the camera")

    def close(self):
        self._cap.release()


# -------------------------------------------------------------- detection

def detect(model, frame_bgr, conf, imgsz, obstacle_classes, hfov_deg):
    """Run YOLO once; return (pets, obstacles), each a list of dicts with
    label, conf, box (x1, y1, x2, y2 pixels) and obstacle (an Obstacle)."""
    height, width = frame_bgr.shape[:2]
    kwargs = {"verbose": False, "conf": conf}
    if imgsz:
        kwargs["imgsz"] = imgsz
    result = model.predict(source=frame_bgr, **kwargs)[0]

    pets, obstacles = [], []
    if result.boxes is None:
        return pets, obstacles
    for box in result.boxes:
        label = model.names[int(box.cls[0].item())]
        if label not in PET_CLASSES and label not in obstacle_classes:
            continue
        x1, y1, x2, y2 = box.xyxy[0].tolist()
        det = {
            "label": label,
            "conf": float(box.conf[0].item()),
            "box": (x1, y1, x2, y2),
            "obstacle": bbox_to_obstacle(x1, y1, x2, y2, width, height, hfov_deg, label=label),
        }
        (pets if label in PET_CLASSES else obstacles).append(det)
    return pets, obstacles


def decide(avoider, pets, obstacles, pet_stop_closeness):
    """Obstacle avoidance, with one pet rule on top: stop (and hold) once a
    pet is close enough, instead of driving into it."""
    command = avoider.update([d["obstacle"] for d in obstacles])
    close_pets = [d for d in pets if d["obstacle"].closeness >= pet_stop_closeness]
    if close_pets:
        best = max(close_pets, key=lambda d: d["conf"])
        return AvoidanceCommand(0.0, 0.0, "PET FOUND", f"{best['label']} {best['conf']:.0%}, holding position")
    return command


# ------------------------------------------------------------ annotation

def load_font(size):
    try:
        return ImageFont.load_default(size=size)
    except TypeError:  # older Pillow: fixed-size bitmap font
        return ImageFont.load_default()


def annotate(frame_bgr, pets, obstacles, command, params, fps, dry_run, max_width=960):
    image = Image.fromarray(np.ascontiguousarray(frame_bgr[:, :, ::-1]))  # BGR -> RGB
    draw = ImageDraw.Draw(image)
    width, height = image.size
    font = load_font(max(14, height // 34))
    font_px = getattr(font, "size", 11)

    for fraction, colour, text in ((params.near_start, (255, 200, 0), "avoid line"), (params.near_stop, (255, 70, 70), "stop line")):
        y = int(fraction * height)
        draw.line([(0, y), (width, y)], fill=colour, width=2)
        draw.text((8, y - font_px - 4), text, fill=colour, font=font)

    for dets, colour in ((obstacles, (255, 70, 70)), (pets, (60, 220, 90))):
        for det in dets:
            x1, y1, x2, y2 = det["box"]
            draw.rectangle([(x1, y1), (x2, y2)], outline=colour, width=3)
            tag = f"{det['label']} {det['conf']:.0%} c={det['obstacle'].closeness:.2f}"
            draw.text((x1 + 4, y1 + 4), tag, fill=colour, font=font)

    banner = (
        f"{'DRY RUN' if dry_run else 'DRIVING'} | {command.state}: {command.reason}",
        f"throttle {command.throttle:.2f}  steer {command.steering_deg:+.0f}  |  {fps:.1f} FPS",
    )
    line_h = int(font_px * 1.3)
    draw.rectangle([(0, 0), (width, line_h * len(banner) + 8)], fill=(0, 0, 0))
    for i, text in enumerate(banner):
        draw.text((8, 4 + i * line_h), text, fill=STATE_COLOURS.get(command.state, (255, 255, 255)), font=font)

    if max_width and width > max_width:
        image = image.resize((max_width, int(height * max_width / width)))
    return image


def to_jpeg(image, quality=70):
    buf = io.BytesIO()
    image.save(buf, "JPEG", quality=quality)
    return buf.getvalue()


# ----------------------------------------------------------- live viewer

class FrameStream:
    def __init__(self):
        self._cond = threading.Condition()
        self._jpeg = None
        self._version = 0

    def publish(self, jpeg):
        with self._cond:
            self._jpeg = jpeg
            self._version += 1
            self._cond.notify_all()

    def wait_next(self, last_version, timeout=2.0):
        with self._cond:
            self._cond.wait_for(lambda: self._version != last_version, timeout)
            return self._jpeg, self._version


PAGE = b"""<!doctype html><title>PAWS obstacle demo</title>
<body style="margin:0;background:#111;color:#ddd;font-family:sans-serif;text-align:center">
<img src="/stream" style="max-width:100%;height:auto"></body>"""


def start_stream_server(stream, port):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == "/":
                self.send_response(200)
                self.send_header("Content-Type", "text/html")
                self.send_header("Content-Length", str(len(PAGE)))
                self.end_headers()
                self.wfile.write(PAGE)
            elif self.path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                version = -1
                try:
                    while True:
                        jpeg, version = stream.wait_next(version)
                        if jpeg is None:
                            continue
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpeg))
                        self.wfile.write(jpeg)
                        self.wfile.write(b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self.send_error(404)

        def log_message(self, *args):
            pass

    server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


# ------------------------------------------------------------------ main

def summarize(dets):
    return ", ".join(f"{d['label']} {d['conf']:.2f} c={d['obstacle'].closeness:.2f}" for d in dets) or "-"


def parse_args():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--drive", action="store_true", help="actually send motor commands (default is a dry run)")
    p.add_argument("--image", help="run one image through the pipeline (no camera, no motors) and save an annotated copy")
    p.add_argument("--camera-index", type=int, default=None, help="use a USB webcam instead of the CSI Pi camera")
    p.add_argument("--swap-rb", action="store_true", help="swap red/blue channels if the live view shows wrong colours")
    p.add_argument("--model-path", default=DEFAULT_MODEL_PATH)
    p.add_argument("--conf", type=float, default=0.35, help="detection confidence floor")
    p.add_argument("--imgsz", type=int, default=None, help="YOLO input size (default: model default, 640)")
    p.add_argument("--obstacle-classes", default=DEFAULT_OBSTACLE_CLASSES, help="comma-separated COCO class names to treat as obstacles")
    p.add_argument("--hfov", type=float, default=66.0, help="camera horizontal field of view in degrees (66 standard, 102 wide)")
    p.add_argument("--near-start", type=float, default=0.62, help="closeness (0-1) where obstacles start to matter")
    p.add_argument("--near-stop", type=float, default=0.85, help="closeness where an obstacle in the path forces a stop")
    p.add_argument("--pet-stop-closeness", type=float, default=0.75, help="closeness where a pet makes the rover stop")
    p.add_argument("--throttle", type=float, default=0.25, help="cruise throttle (0-1)")
    p.add_argument("--max-seconds", type=float, default=120.0, help="stop automatically after this long")
    p.add_argument("--stream-port", type=int, default=8081, help="live view port (0 disables)")
    p.add_argument("--verbose", action="store_true", help="print a status line every frame")
    p.add_argument("--save-annotated", default="obstacle_demo_out.jpg", help="output path for --image mode")
    args = p.parse_args()
    if args.near_stop <= args.near_start:
        p.error("--near-stop must be greater than --near-start")
    return args


def run_single_image(args, model, params, obstacle_classes):
    frame_bgr = np.ascontiguousarray(np.array(Image.open(args.image).convert("RGB"))[:, :, ::-1])
    pets, obstacles = detect(model, frame_bgr, args.conf, args.imgsz, obstacle_classes, args.hfov)
    command = decide(ObstacleAvoider(params), pets, obstacles, args.pet_stop_closeness)
    print(f"pets:      {summarize(pets)}")
    print(f"obstacles: {summarize(obstacles)}")
    print(f"decision:  {command.state} -- {command.reason} (throttle {command.throttle:.2f}, steering {command.steering_deg:+.1f})")
    annotate(frame_bgr, pets, obstacles, command, params, fps=0.0, dry_run=True).save(args.save_annotated)
    print(f"annotated image saved to {args.save_annotated}")


def main():
    args = parse_args()
    obstacle_classes = {c.strip() for c in args.obstacle_classes.split(",") if c.strip()}
    params = AvoidanceParams(
        hfov_deg=args.hfov, near_start=args.near_start, near_stop=args.near_stop, cruise_throttle=args.throttle
    )

    model = YOLO(args.model_path)
    print(f"Loaded YOLO model from {args.model_path} (torch threads: {torch.get_num_threads()})")

    if args.image:
        run_single_image(args, model, params, obstacle_classes)
        return

    #audio
    mic = audio_capture()
    last_audio_analysis = 0.0
    latest_audio_result = None
    dog_prob = None
    cat_prob = None
    audio_embeddings = None
    dog_present = False
    cat_present = False
    dog_emotion = False
    cat_emotion = False

    motor_driver = None
    if args.drive:
        import esp32_link
        import motor_driver as motor_driver_module

        esp32_link.get_link()  # fail fast, with a clear message, if the ESP32 isn't reachable
        motor_driver = motor_driver_module

    stream = None
    if args.stream_port:
        stream = FrameStream()
        start_stream_server(stream, args.stream_port)
        print(f"Live view: http://<this Pi's IP>:{args.stream_port}   (find the IP with `hostname -I`; this host is {socket.gethostname()})")

    camera = UsbCamera(args.camera_index) if args.camera_index is not None else PiCamera()
    avoider = ObstacleAvoider(params)

    if args.drive:
        print("\n*** DRIVE MODE: the rover WILL MOVE. It cannot see walls, boxes, cones or anything outside the obstacle list. ***")
        print("*** Keep the area clear and a hand on the power switch. Ctrl+C stops it. ***")
        for n in (3, 2, 1):
            print(f"starting in {n}...")
            time.sleep(1.0)
    else:
        print("DRY RUN: no motor commands will be sent. Add --drive to move the rover.")

    #audio
    mic.start()

    start = time.time()
    fps_t0, fps_frames, fps = start, 0, 0.0
    last_state, last_print = None, 0.0
    try:
        while time.time() - start < args.max_seconds:
            frame = camera.read()
            if args.swap_rb:
                frame = frame[:, :, ::-1]
            frame = np.ascontiguousarray(frame)


            #audio
            #getting initial audio embeddings
            now = time.time()
            is_audio_fresh = False
            if now - last_audio_analysis >= AUDIO_ANALYSIS_INTERVAL:
                waveform = mic.get_waveform(4.8)
                if waveform is not None:
                    latest_audio_result = (paws_audio_model.examine_audio(waveform))

                    dog_prob = latest_audio_result["dog_prob"]
                    cat_prob = latest_audio_result["cat_prob"]
                    audio_embeddings = latest_audio_result["embeddings"]
                last_audio_analysis = now
                is_audio_fresh = True

            #deciding what to do with embeddings
            #dog_present and dog_emotion result will be reported to dashboard
            #same goes for cat_present and cat_emotion
            if is_audio_fresh==True:
                if dog_prob>=0.8:
                    dog_present = True
                    dog_emotions = paws_audio_model.get_dog_emotion(audio_embeddings)
                    dog_emotion_prob = dog_emotions["dog_negative_prob"]
                    if dog_emotion_prob>=0.8:
                        dog_emotion = True # True if a negative emotion is sensed
                if cat_prob>=0.8:
                    cat_present = True
                    cat_emotions = paws_audio_model.get_cat_emotion(audio_embeddings)
                    cat_emotion_prob = cat_emotions["cat_nonnegative_prob"]
                    if cat_emotion_prob>=0.8:
                        cat_emotion = True # True if a nonnegative emotion is sensed
                if dog_prob<=0.5:
                    dog_preesent = False
                    cat_emotion = False
                if cat_prob<=0.5:
                    cat_present = False
                    cat_emotion = False


            try:
                pets, obstacles = detect(model, frame, args.conf, args.imgsz, obstacle_classes, args.hfov)
            except Exception as e:
                print(f"Detection error ({e}) -- stopping this cycle")
                if motor_driver:
                    motor_driver.send_motor_command(0.0, 0.0, verbose=False)
                continue

            command = decide(avoider, pets, obstacles, args.pet_stop_closeness)
            if motor_driver:
                motor_driver.send_motor_command(command.throttle, command.steering_deg, verbose=False)

            fps_frames += 1
            now = time.time()
            if now - fps_t0 >= 2.0:
                fps, fps_t0, fps_frames = fps_frames / (now - fps_t0), now, 0

            if args.verbose or command.state != last_state or now - last_print >= 1.0:
                print(
                    f"{time.strftime('%H:%M:%S')} {command.state:<9} {command.reason} | "
                    f"thr {command.throttle:.2f} steer {command.steering_deg:+5.1f} | "
                    f"pets: {summarize(pets)} | obstacles: {summarize(obstacles)} | {fps:.1f} FPS"
                )
                last_state, last_print = command.state, now

            if stream:
                stream.publish(to_jpeg(annotate(frame, pets, obstacles, command, params, fps, dry_run=not args.drive)))
        print(f"\nReached --max-seconds ({args.max_seconds:.0f}s), stopping.")
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        #audio
        mic.stop()

        if motor_driver:
            motor_driver.stop()
        camera.close()
        print("Stopped.")


if __name__ == "__main__":
    main()
