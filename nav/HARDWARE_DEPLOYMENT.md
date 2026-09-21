# PAWS Rover — Raspberry Pi 5 Deployment Commands

Commands to get the navigation stack running on the actual Raspberry Pi 5
(the rover's onboard compute), not the PyBullet simulation. Run these
directly on the Pi over SSH or a connected terminal.

**Read "What this validates vs. what it doesn't" at the bottom before
assuming a passing run here means the rover can autonomously drive
itself.**

---

## 1. One-time setup

### 1.1 Clone the repo (or pull latest if already cloned)

```bash
git clone https://github.com/Mukund1608/PAWS_Rover.git
cd PAWS_Rover
git checkout hardware-deployment
```

```bash
# if already cloned
cd PAWS_Rover
git fetch origin
git checkout hardware-deployment
git pull
```

`hardware-deployment` is the branch built for this doc specifically — it
has the simulation scripts and 3D/audio/texture assets stripped out, and
keeps only the tested `paws_nav/` algorithm modules, the dashboard, and
the hardware glue scripts (`gps_feed.py`, `motor_driver.py`,
`heading_bridge.py`, `detection_worker.py`).

### 1.2 Confirm Python version

```bash
python3 --version
```

Requires Python 3.9+ (the codebase has no version-specific syntax, but
matches what's been tested — flag it if the Pi ships something older).

### 1.3 Create and activate a virtual environment

```bash
python3 -m venv ~/paws_venv
source ~/paws_venv/bin/activate
```

### 1.4 Install navigation stack dependencies

```bash
cd PAWS_Rover/nav
pip install --upgrade pip
pip install -r requirements.txt
```

### 1.5 Install dashboard + detection dependencies

```bash
cd ../paws-dashboard
pip install -r requirements.txt
```

`ultralytics` (YOLO) and `opencv-python` are heavier installs on ARM —
expect this step to take a while on the Pi 5. If `opencv-python` fails
to build from source, install the Pi-specific wheel instead:

```bash
pip install opencv-python-headless
```

### 1.6 Confirm the YOLO weights file is present

```bash
ls -lh PAWS_Rover/paws-dashboard/yolov8n.pt
```

This is `detection_worker.py`'s default model path. If it's missing,
copy it over from the dev machine or re-download the `yolov8n.pt`
weights from Ultralytics.

---

## 2. Validate the navigation algorithms on the Pi

This is the actual "does our nav pipeline work" check for today — it
runs the full test suite for every pure-Python module (A* path
planning, lawnmower coverage, heading controller, visual servoing,
GPS/bearing math, mission state machine) directly on the Pi's hardware
and OS, catching anything that only breaks on ARM (numpy build issues,
floating-point differences, etc.).

```bash
cd PAWS_Rover/nav
source ~/paws_venv/bin/activate
pytest tests/ -v
```

All tests should pass unchanged from the dev machine — none of these
modules have a simulator dependency, so a pass here is a real, honest
signal.

---

## 3. Run the dashboard (real, not sim-specific)

```bash
cd PAWS_Rover/paws-dashboard
source ~/paws_venv/bin/activate
python app.py
```

Note the Pi's IP address so it can be reached from a browser on the same
network:

```bash
hostname -I
```

Then open `http://<pi-ip-address>:5001` from your laptop/phone on the
same Wi-Fi.

---

## 4. Run the YOLO detection worker (real inference, on the Pi)

```bash
cd PAWS_Rover/nav
source ~/paws_venv/bin/activate
python scripts/detection_worker.py --dashboard-url http://127.0.0.1:5001
```

**This will connect and load the model, but will sit idle** — see the
gap explained below. It's still worth running now to confirm YOLO
actually loads and to benchmark real inference speed on the Pi 5 +
Hailo AI HAT (target: 15–25 FPS, 10 FPS minimum), independent of
whether real camera frames are flowing in yet:

```bash
python -c "
import time, numpy as np
from ultralytics import YOLO
model = YOLO('../paws-dashboard/yolov8n.pt')
frame = np.zeros((480, 640, 3), dtype=np.uint8)
for _ in range(20):
    t0 = time.time()
    model.predict(source=frame, verbose=False)
    print(f'{1 / (time.time() - t0):.1f} FPS')
"
```

---

## 5. Placeholder glue scripts (fill in as hardware gets wired up)

Three of the four real blockers now have placeholder scripts in
`nav/scripts/` so the pipeline can be exercised end-to-end on the Pi
today, with clearly marked `TODO`s for exactly where to drop in the
real sensor/motor code once wiring is finalized. **Nothing in the
tested `paws_nav/` algorithm modules had to change** — every placeholder
just calls the same functions real hardware will call.

- **`gps_feed.py`** — `read_gps_fix()` (lat/lon) and
  `read_compass_heading_deg()` (rover's own facing direction, needed by
  `heading_controller` separately from GPS position). Both currently
  return fixed fake values. TODO comments in the file show the NEO-6M
  serial/NMEA parsing to drop in, and the IMU/magnetometer read (or
  GPS-course-over-ground fallback) for heading.
- **`motor_driver.py`** — `send_motor_command(left_cmd, right_cmd)`
  currently just logs to the console. TODO comments show both realistic
  options: serial to an ESP32 (the "ESP32-facing ROS node"
  `heading_controller.py`'s own docstring already anticipates), or
  direct GPIO/PWM via `gpiozero`.
- **`heading_bridge.py`** — the actual real-hardware navigation loop:
  reads GPS + heading (`gps_feed`), computes a target bearing
  (`paws_nav.bearing.bearing_deg`), computes motor commands
  (`paws_nav.heading_controller.compute_motor_commands`), and sends them
  (`motor_driver`). Run it now with placeholder I/O to confirm the whole
  chain executes on the Pi without errors:
  ```bash
  cd PAWS_Rover/nav/scripts
  python heading_bridge.py --target-lat 42.3875 --target-lon -72.5290
  ```
  Once `gps_feed.py`/`motor_driver.py` are filled in with real
  hardware, this script needs **no changes** to start actually driving.
- **`detection_worker.py`** — now also supports `--camera-index`, which
  reads frames directly from a local camera in its own loop instead of
  requiring the dashboard to relay sim frames. This closes the
  dashboard-dependency gap flagged earlier: detection now works whether
  or not the dashboard is up.
  ```bash
  python detection_worker.py --camera-index 0
  ```
  Currently uses `cv2.VideoCapture` (works with any USB/UVC webcam
  today) — swap for `picamera2` in `capture_camera_frame()` if the real
  rover camera turns out to be a CSI ribbon camera instead of USB.

## 6. What's still a real gap

1. **No real obstacle map.** A* currently consumes a hand-typed
   obstacle list. Per your earlier call, the plan for the hardware demo
   is a one-time pre-survey of the real obstacle field, in the same
   `CircleObstacle`/`BoxObstacle` format `path_planning.py` already
   expects — a manual measurement task, not code.
2. **Real-time obstacle sensing** (camera-based or a range sensor +
   VFH) is not needed for the pre-surveyed-map demo scope, but remains
   the honest next step if the rover ever needs to handle an obstacle
   that wasn't in that survey.
3. Every placeholder above needs its `TODO` filled in with the actual
   part numbers/protocols once wiring is finalized — tracked in each
   file, not duplicated here.

---

## 7. Honest summary of what a clean run through Sections 1–5 actually proves

- The navigation math is portable and correct on the Pi's real hardware/OS — not just the dev machine.
- The dashboard and YOLO inference both run natively on the Pi at usable speed.
- The full GPS → bearing → heading-controller → motor-command chain executes correctly end-to-end on the Pi, with placeholder I/O standing in for real sensors/motors.
- Detection no longer requires the dashboard to be running.
- It does **not** yet prove the rover can autonomously navigate anything for real, because the placeholders return fake data / just log instead of touching real hardware. Don't present a passing run here as "navigation pipeline works on hardware" without that caveat — it proves the software chain is correct and wired together, not that real sensors/motors are integrated yet.
