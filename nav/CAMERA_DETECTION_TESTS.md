# Camera + Dog Detection Tests (Raspberry Pi)

Run these on the Pi, from the `hardware-deployment` branch, in order. Each
test answers one specific question, and the numbers you collect decide what
we build next (obstacle detection, resolution, how much CPU is left over), so
please write them down rather than just eyeballing a pass/fail.

| Test | Question it answers | Rover moves? |
|------|---------------------|--------------|
| 0 | Who owns the camera: the interface or our detector? | No |
| 1 | How fast does YOLO actually run on this Pi? | No |
| 2 | Does the worker see a dog at all, end to end? | No |
| 3 | How far away can it see a dog, and how reliably? | No |
| 4 | Does detection still work while the rover drives? | **Yes** |

**Important:** the 20-30 FPS you see on the interface is the camera feed
arriving on the laptop. It measures capture + encoding + network, **not**
YOLO. Test 1 is the first real detection-speed number.

---

## Before you start

- On the Pi: `git checkout hardware-deployment && git pull`, venv active
  (`source ~/paws_venv/bin/activate`). Setup details are in
  `HARDWARE_DEPLOYMENT.md` section 1 (`picamera2` is an apt package and the
  venv needs `--system-site-packages`).
- Confirm the YOLO weights exist: `ls -lh paws-dashboard/yolov8n.pt`
- **Measure and write down the camera's mounting height (lens to ground, cm)
  and its tilt angle.** It doesn't change any test, but we need both later to
  estimate obstacle distance from the image.
- All commands below assume you start in `PAWS_Rover/nav` unless a block says
  otherwise.

---

## Test 0: who owns the camera?

The Pi's camera stack lets **only one process** open the camera at a time. If
the interface holds it, our detector can't. Run this one-liner twice:

```bash
python -c "from picamera2 import Picamera2; p = Picamera2(); p.start(); print('camera opened, frame shape:', p.capture_array().shape); p.stop(); p.close()"
```

- **(a) With the interface stopped.** Expect it to print a frame shape. If it
  fails here, it's a setup problem, not an ownership one: see Troubleshooting.
- **(b) With the interface running and showing the camera feed.** If it
  fails with something like "Pipeline handler in use by another process" or
  "Device or resource busy", the interface owns the camera.

Report which of (a)/(b) succeeded. For every test below that needs the
camera (2, 3, 4), the interface has to be **stopped** unless we decide
otherwise after seeing this result.

---

## Test 1: YOLO inference speed (no camera needed)

> This times the **CPU**. To compare against the Hailo AI HAT, run `scripts/hailo_check.py` (see `HAILO_SETUP.md`); it times both.

This times the model on camera-sized frames, in four combinations:
1 thread vs 4 threads (the worker is currently hard-coded to 1) and two input
sizes (640 is the default; 960 helps small, distant dogs but is slower).

```bash
python - <<'EOF'
import time
import numpy as np
import torch
from ultralytics import YOLO

model = YOLO("../paws-dashboard/yolov8n.pt")
frame = np.random.randint(0, 255, (720, 1280, 3), dtype=np.uint8)  # camera-sized
N = 30
for imgsz in (640, 960):
    for threads in (1, 4):
        torch.set_num_threads(threads)
        model.predict(source=frame, imgsz=imgsz, verbose=False)  # warm-up
        t0 = time.time()
        for _ in range(N):
            model.predict(source=frame, imgsz=imgsz, verbose=False)
        print(f"imgsz={imgsz} threads={threads}: {N / (time.time() - t0):.1f} FPS")
EOF
```

Run it **twice**:

- **A.** Interface and camera stream stopped.
- **B.** Interface running and streaming the camera (it still encodes frames
  on the CPU, which is what competes with YOLO).

Record the results:

| Condition | imgsz | threads | FPS |
|-----------|-------|---------|-----|
| A (stream off) | 640 | 1 | |
| A (stream off) | 640 | 4 | |
| A (stream off) | 960 | 1 | |
| A (stream off) | 960 | 4 | |
| B (stream on) | 640 | 1 | |
| B (stream on) | 640 | 4 | |
| B (stream on) | 960 | 1 | |
| B (stream on) | 960 | 4 | |

How we'll read it: the requirement is a 10 FPS floor, 15-25 as the target.
If 640 / 4 threads / stream on stays above ~15, we have headroom for
obstacle classes and possibly a larger input size. Between 10 and 15 is
usable but leaves no room to add anything. Below 10 we'll need a faster
export (NCNN), a smaller input, or the Hailo path.

(The test frame is random noise, which gives the model nothing to detect, so
real frames can run a hair slower. Treat the numbers as slightly optimistic.)

---

## Test 2: live detection sanity check

Stop the interface first (Test 0 told us whether that's required). Then:

```bash
python -u scripts/detection_worker.py --picamera
```

It loads the model (about 10-30 s), then tries for ~5 s to reach a dashboard
and continues without one. **That wait and the "Dashboard not reachable"
message are expected.** It then prints one line per frame.

Hold a dog photo about 1-2 m in front of the camera:

- Dog in view: lines show `'detected': True, 'animal': 'dog'` with a
  confidence.
- Dog removed: lines show `'detected': False`.
- Hold up a non-dog object (a chair, a backpack): expect `False`.

A stuffed toy usually gets classified "teddy bear", and the worker only
reports dog/cat, so a toy showing `False` is expected, not a bug.

Stop with Ctrl+C. If this passes, move on to Test 3.

---

## Test 3: dog detection range (rover stationary)

The rover stays put, and only the dog moves. **Use a real dog (with its
handler) or a life-size standing cutout or print, about 0.5 m tall.** A photo
on a phone isn't valid here: at 10 m it appears far smaller than a real dog.

Setup: camera at its final mounted height and tilt, dog **side-on** and
centered in the frame, distances measured with a tape. Test at **1.5, 3, 5,
7.5 and 10 m**.

First define a small helper that summarizes a log (paste once per terminal):

```bash
summarize() {
  hits=$(grep -c "'detected': True" "$1")
  total=$(grep -c "'detected': " "$1")
  avg=$(grep "'detected': True" "$1" | sed -E "s/.*'confidence': ([0-9.]+).*/\1/" | awk '{s+=$1; n++} END {if (n) printf "%.1f", s/n; else print "n/a"}')
  echo "$1: $hits/$total frames detected, avg confidence $avg%"
}
```

For each distance, place the dog **before** starting the run, then run
(replace `3m` with the distance; the 60 s timeout includes the 10-30 s model
load, so you get roughly 30-50 s of frames):

```bash
timeout -s INT 60 python -u scripts/detection_worker.py --picamera 2>&1 | tee dist_3m.log
```

Then:

```bash
summarize dist_3m.log
```

Fill in the table (hit rate = frames detected / total frames):

| Distance | Frames detected / total | Hit rate | Avg confidence | Notes (lighting, indoor/outdoor) |
|----------|--------------------------|----------|----------------|-----------------------------------|
| 1.5 m | | | | |
| 3 m | | | | |
| 5 m | | | | |
| 7.5 m | | | | |
| 10 m | | | | |

Then, at **3 m** only, repeat with each of these and note what changes:

- dog head-on instead of side-on
- dog about half hidden behind a chair
- a **decoy with no dog** (a person standing, a chair, a backpack). Any
  `True` here is a **false positive**: report the object and the confidence.
- different lighting (outdoors in sun, in shade, dim indoors)

The team's stated targets are detection at 3-10 m and 80%+ confidence.
Expect 10 m to be marginal (a medium dog is only about 50 px tall in a 720p
frame at that range). That's useful data, not a failure.

---

## Test 4: detection while driving (optional, rover moves)

Same safety rules as the box test: a clear area, someone with a hand on the
power, and **no obstacle sensing exists yet**, so keep the dog **at least
1.5 m to the side of the route**, never in it.

Terminal A (start this first and wait for "Reading frames from the CSI Pi
Camera Module 3"):

```bash
python -u scripts/detection_worker.py --picamera 2>&1 | tee moving.log
```

Terminal B:

```bash
cd scripts && python box_test.py
```

When the box test finishes, Ctrl+C terminal A and run `summarize moving.log`.
Compare the hit rate with the stationary result at a similar distance, and
note whether the lines show slowdowns (driving vibration, CPU load) or
detections dropping out during turns.

---

## What to send back

1. Test 0: did (a) and (b) succeed? Any exact error text from (b).
2. Test 1: the filled-in FPS table.
3. Test 3: the filled-in distance table, plus the decoy/false-positive and
   lighting notes.
4. Test 4 (if run): the `summarize` line and what you saw.
5. The camera mount height (cm) and tilt angle.
6. Where the interface's code lives and how it opens the camera, so we can
   decide how detection and the interface share the camera.

---

## Troubleshooting

- **`ModuleNotFoundError: picamera2`**: it's an apt package, not pip
  (`sudo apt install -y python3-picamera2`), and the venv must be created
  with `--system-site-packages` (`HARDWARE_DEPLOYMENT.md` 1.3 and 1.7).
- **Camera busy / "Pipeline handler in use"**: another process holds it. Find
  it with `ps aux | grep -E "python|rpicam|libcamera" | grep -v grep`, stop
  it, and retry.
- **Model file not found**: `ls paws-dashboard/yolov8n.pt` from the repo
  root. The worker's default path is `paws-dashboard/yolov8n.pt`.
- **Test 3 shows 0 total frames**: the 60 s timeout ended before the model
  finished loading. Raise it to 90.
- **Sluggish first frames**: the first few inferences include warm-up; ignore
  them.

---

## Known limits of the worker today

- It prints one line per frame and has no FPS counter, CSV, or frame saving,
  which is why Tests 3-4 use `tee` and `grep`. We'll add proper logging once
  we know how the interface and detector share the camera.
- It's hard-coded to 1 CPU thread (`torch.set_num_threads(1)`, a workaround
  for the Mac it was developed on). Test 1 shows what that costs on the Pi.
- It reports only dog and cat. Obstacle classes aren't wired in yet.
