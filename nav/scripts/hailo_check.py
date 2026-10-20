"""Check the Hailo AI HAT backend on the Raspberry Pi, and time it against the CPU.

Run this ON THE PI before turning the HAT on for the demo:

    python scripts/hailo_check.py

It runs the same photo through the CPU model and through the HAT, prints
what each found, checks that the HAT agrees with the CPU on the confident
detections (same class, overlapping box), and times both. If it passes it
tells you how to switch the demos over; if not, it prints what it got so
the problem can be found.

Needs: the HAT's software (`sudo apt install hailo-all`, then a reboot),
the YOLO weights (paws-dashboard/yolov8n.pt), and `ultralytics`.
"""

import argparse
import os
import sys
import time
import traceback

import numpy as np
from PIL import Image

import detector_backends as db
from paws_nav.detection_geometry import agreement

NAV_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_MODEL = os.path.join(os.path.dirname(NAV_DIR), "paws-dashboard", "yolov8n.pt")


def sample_image():
    import ultralytics

    return os.path.join(os.path.dirname(ultralytics.__file__), "assets", "bus.jpg")


def detections(model, frame_bgr, conf):
    out = []
    for box in model.predict(source=frame_bgr, verbose=False, conf=conf)[0].boxes:
        out.append((model.names[int(box.cls[0].item())], float(box.conf[0].item()), tuple(box.xyxy[0].tolist())))
    return sorted(out, key=lambda d: -d[1])


def timeit(model, frame_bgr, conf, runs):
    for _ in range(3):  # warm-up
        model.predict(source=frame_bgr, verbose=False, conf=conf)
    start = time.time()
    for _ in range(runs):
        model.predict(source=frame_bgr, verbose=False, conf=conf)
    return runs / (time.time() - start)


def describe_raw(raw):
    """A short description of what the HAT returned, for debugging a format mismatch."""
    if isinstance(raw, dict):
        return {k: describe_raw(v) for k, v in raw.items()}
    if isinstance(raw, (list, tuple)):
        first = next((x for x in raw if getattr(x, "size", 1)), None)
        return f"{type(raw).__name__}[{len(raw)}] of {describe_raw(first) if first is not None else 'empties'}"
    return f"{type(raw).__name__}{getattr(raw, 'shape', '')}"


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--image", help="photo to test on (default: the sample bus photo that ships with ultralytics)")
    p.add_argument("--hef", help="compiled model to use (default: the first YOLOv8 .hef in /usr/share/hailo-models that loads)")
    p.add_argument("--model-path", default=DEFAULT_MODEL, help="the CPU model to compare against")
    p.add_argument("--conf", type=float, default=0.35)
    p.add_argument("--runs", type=int, default=50, help="inferences to time")
    args = p.parse_args()

    import torch

    torch.set_num_threads(int(os.environ.get("PAWS_TORCH_THREADS", 1 if sys.platform == "darwin" else (os.cpu_count() or 1))))
    path = args.image or sample_image()
    frame = np.ascontiguousarray(np.array(Image.open(path).convert("RGB"))[:, :, ::-1])
    print(f"Test image: {path} ({frame.shape[1]}x{frame.shape[0]})\n")

    print("== CPU model ==")
    cpu = db._cpu(args.model_path)
    cpu_dets = detections(cpu, frame, args.conf)
    for label, conf, _ in cpu_dets:
        print(f"  {label:<14}{conf:.2f}")

    print("\n== Hailo AI HAT ==")
    try:
        hailo = db.YOLO(args.model_path, backend="hailo", hef=args.hef, validate=False)  # this script is the detailed check
        hailo_dets = detections(hailo, frame, args.conf)
    except Exception as e:
        print(f"  FAILED to run on the HAT: {e}")
        traceback.print_exc()
        raw = getattr(locals().get("hailo"), "last_raw", None)
        if raw is not None:
            print(f"  raw output was: {describe_raw(raw)}")
        print("\nRESULT: FAIL. The demos will use the CPU on their own (the startup self-check refuses a HAT that fails). Send this output to whoever maintains the code.")
        return 1
    if getattr(hailo, "_using_fallback", False):
        print("  The HAT failed at runtime and it fell back to the CPU, see the warning above.")
        print("\nRESULT: FAIL. The demos will use the CPU on their own.")
        return 1
    print(f"  model: {hailo.hef_path}")
    for label, conf, _ in hailo_dets:
        print(f"  {label:<14}{conf:.2f}")

    matched, total, extra = agreement(cpu_dets, hailo_dets)
    print(f"\nAgreement: the HAT found {matched} of the CPU's {total} confident detections "
          f"(same class, boxes overlapping) and {extra} confident detection(s) the CPU did not.")
    print("(The HAT runs a different, larger model than yolov8n.pt, so a few differences are normal.)")

    print(f"\n== Speed ({args.runs} runs each, including resize and decoding) ==")
    cpu_fps, hailo_fps = timeit(cpu, frame, args.conf, args.runs), timeit(hailo, frame, args.conf, args.runs)
    print(f"  CPU:  {cpu_fps:6.1f} FPS\n  HAT:  {hailo_fps:6.1f} FPS   ({hailo_fps / cpu_fps:.1f}x)")

    ok = total > 0 and matched >= 0.8 * total and extra <= 3 and bool(hailo_dets)
    if ok:
        print("\nRESULT: PASS. Nothing to switch on: the demos use the HAT by default (PAWS_BACKEND=auto) and "
              "run this same check at startup. Their first lines should say 'Hailo AI HAT backend ... self-check passed'.")
        return 0
    print("\nRESULT: FAIL. The HAT's detections don't match the CPU's well enough. The demos will use the CPU "
          "on their own (the startup self-check refuses a HAT like this). Send this output to whoever maintains the code.")
    return 1


if __name__ == "__main__":
    sys.exit(main())
