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

`--system-site-packages` is needed so the venv can see `picamera2`
(installed system-wide in step 1.7, since it can't be `pip install`ed):

```bash
python3 -m venv ~/paws_venv --system-site-packages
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

### 1.7 Install picamera2 (system package, not pip)

```bash
sudo apt update
sudo apt install -y python3-picamera2
```

`picamera2` needs the Pi's system `libcamera` stack, so it can't be
installed via `pip install` inside the venv — this is why the venv in
step 1.3 was created with `--system-site-packages`. If you already
created the venv without that flag, delete and recreate it
(`rm -rf ~/paws_venv`, then redo step 1.3).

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

> **AI HAT:** detection uses the Hailo AI HAT by default when it's there, after a startup self-check against the CPU, and falls back to the CPU if anything is off. Nothing to switch on; see `HAILO_SETUP.md`.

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

## 5. The real architecture: ESP32 as the sensor/motor hub

GPS and the IMU are both wired to the ESP32 (not the Pi), and the ESP32
also drives the ESC + steering servo directly. So the ESP32 is the hub
for everything, talking to the Pi over one USB serial link. See
`esp32_firmware/` at the repo root:

- **`esp32_firmware/paws_rover_firmware/paws_rover_firmware.ino`** —
  flash this to the ESP32 (Arduino IDE or PlatformIO). Reads GPS
  (GPIO16/17) and the BMI270 IMU (I2C, GPIO21/22, best-effort), drives
  the ESC (GPIO18) and steering servo (GPIO19) via standard RC PWM, and
  speaks the protocol below to the Pi over USB. Requires the
  `TinyGPSPlus`, `ESP32Servo`, `Adafruit BMI270`, and
  `Adafruit Unified Sensor` Arduino libraries (Library Manager).
- **`esp32_firmware/PROTOCOL.md`** — the exact serial protocol (one
  line per message, `GPS,<lat>,<lon>` / `IMU,...` from the ESP32,
  `CMD,<throttle>,<steering_deg>` from the Pi). **Read this before
  touching the firmware or the Pi-side code** — both sides must agree
  on it exactly. Also documents the failsafe (ESP32 stops the motors if
  it doesn't hear a command for 1 second) and two things that are
  **not yet verified and must be bench-tested with wheels off the
  ground**: the ESC's neutral throttle point, and the steering sign.

### Why there's no direct compass heading

The BMI270 is accelerometer + gyroscope only — no magnetometer — so
nothing on the rover can give an absolute compass heading directly.
`gps_feed.py` computes heading from two consecutive GPS fixes instead
(course over ground), which only works once the rover has moved a
meaningful distance and returns `None` otherwise. `heading_bridge.py`
holds the rover still (`throttle=0`) whenever a fix or heading isn't
available yet, rather than guessing.

### Rover shape: throttle + steering, not left/right wheels

One drive motor (the ESC) and one steering servo — not two
independently-driven wheels. `heading_controller.py` gained a new
`compute_ackermann_command()` alongside the original
`compute_motor_commands()` (kept for any future differential-drive use)
specifically for this — it outputs `(throttle, steering_deg)` instead
of `(left_cmd, right_cmd)`.

### The Pi-side scripts (now real, not placeholders)

- **`esp32_link.py`** (new) — owns the one shared serial connection to
  the ESP32 (default `/dev/ttyUSB0` @ 115200 baud — **not yet confirmed
  against the real hardware**, run `ls /dev/tty*` before/after plugging
  in the ESP32 to check). A background thread continuously parses
  incoming `GPS`/`IMU` lines; `gps_feed.py` and `motor_driver.py` both
  read/write through this same connection.
- **`gps_feed.py`** — `read_gps_fix()` returns the ESP32's latest
  relayed fix, or `None` if none has arrived yet.
  `read_compass_heading_deg()` returns the course-over-ground heading,
  or `None` if there isn't enough movement yet to compute one.
- **`motor_driver.py`** — `send_motor_command(throttle, steering_deg)`
  sends a real `CMD` line over the ESP32 link. Run its bench self-test
  **with the wheels off the ground** before trusting it on the rover:
  ```bash
  cd PAWS_Rover/nav/scripts
  python motor_driver.py
  ```
- **`heading_bridge.py`** — the real navigation loop: GPS/heading →
  `bearing.bearing_deg()` → `compute_ackermann_command()` →
  `motor_driver.send_motor_command()`. This is the actual "drive to a
  GPS coordinate" test:
  ```bash
  cd PAWS_Rover/nav/scripts
  python heading_bridge.py --target-lat <lat> --target-lon <lon>
  ```

### First test tonight: bench check, then an open-loop box drive (no GPS)

GPS needs open sky and hasn't been tested at all yet, so don't start
with `heading_bridge.py` — run these two steps first, indoors, to
verify the motor/steering/ESP32 chain in isolation:

**Step 1 — bench check, wheels off the ground, before anything else:**
```bash
cd PAWS_Rover/nav/scripts
python motor_driver.py
```
Confirms two things nobody has verified yet (see `PROTOCOL.md`'s
"Known unverified assumptions"): that `throttle=0` actually means the
motor doesn't spin, and that steering moves the correct direction. If
either is backwards, fix it in `writeMotorOutputs()` in the `.ino`
firmware (not the Python code) and reflash before continuing.

**Step 2 — `box_test.py`, an open-loop drive test, no GPS involved:**
```bash
cd PAWS_Rover/nav/scripts
python box_test.py
```
Sends a timed sequence of drive-straight / curve-left commands
directly to the ESP32 — no GPS, no heading feedback, nothing beyond
what step 1 already confirmed works. This is the "does it drive itself
through a simple pattern" test for tonight, entirely decoupled from the
GPS-dependent `heading_bridge.py`.

**Important**: this rover steers like a car (one throttle + one
steering servo), not a tank — it cannot pivot in place. "Turning left"
in this test means driving forward with the wheels angled left, so the
resulting path is a rounded rectangle, not four sharp 90° corners.
`box_test.py`'s `TURN_DURATION_S` is an untuned guess for how long that
takes to come around ~90° — watch the first run and adjust it by eye,
don't expect a clean square immediately. Run it somewhere clear, with
someone ready to Ctrl+C or cut power — it has no obstacle awareness and
no stopping condition besides time.

**Step 3 (optional) — `lawnmower_circuit.py`, the box test's bigger
sibling.** Straight strips joined by U-turns that alternate left and
right, so the path snakes like a lawnmower pass. Same idea as the box
test (open-loop, no GPS, no obstacle sensing), and only the shape
differs. It is not the search algorithm.

```bash
cd PAWS_Rover/nav/scripts
python lawnmower_circuit.py --dry-run     # prints the plan and total time, never touches the ESP32
python lawnmower_circuit.py --strips 2    # tune the U-turn first: one turn only
python lawnmower_circuit.py               # full circuit (4 strips by default)
```

Each U-turn is two quarter-turns at full lock. With `--strips 2`, check
the rover comes out of the turn heading back **parallel** to where it
started, and adjust `--turn-s` until it does (the default 1.5 s is an
untuned guess, same as the box test). Then add strips, and use
`--spacing-s` to widen the gap between strips (the gap is about twice the
turning radius plus whatever `--spacing-s` adds). Same safety rules as the
box test: clear area, a hand on the power switch.

**Step 4 (optional) — `lawnmower_with_detection.py`: the lawnmower circuit
and camera detection in one run.** One process owns the camera, runs the
same pet/obstacle detection as `obstacle_demo.py`, and plays the
`lawnmower_circuit.py` plan at the same time. (The two can't be run as
separate scripts: both write to the ESP32 link, and the camera only opens
once.) Stop the team interface first, since it holds the camera.

```bash
cd PAWS_Rover/nav
python scripts/lawnmower_with_detection.py                       # dry run: camera + live view, plan's clock runs, no motor commands
python scripts/lawnmower_with_detection.py --strips 2 --drive    # drive a short version
```

- **Path clear:** the plan keeps running.
- **Obstacle ahead:** the rover **stops and the plan's clock pauses with
  it**, then carries on from the same spot when the path clears. It does
  not swerve, because the plan is open-loop (timed commands) and a detour
  would leave the rest of the pattern in the wrong place.
- **Blocked longer than `--max-wait-s`** (default 15 s, e.g. a chair that
  never moves): it gives up and ends the run.
- **A pet gets close:** it stops and ends the run.
- Uses the same flags as the two scripts it combines (`--strips`,
  `--turn-s`, ... and `--near-start`, `--near-stop`, `--swap-rb`, ...). The
  avoid/stop lines need tuning first, per `OBSTACLE_DEMO.md`.
- Full run order, caveats and what to report back: `LAWNMOWER_WITH_DETECTION.md`.
- Ultrasonic is not part of this script. Camera only: walls, boxes and cones
  are invisible to it, and it is open-loop and untuned, so use a clear area,
  furniture and people as the obstacles, and a hand on the power switch.

Only move on to `heading_bridge.py` (real GPS-driven navigation,
outdoors, open sky required) once the above look correct.
- **`detection_worker.py`** — now supports `--picamera` (the real CSI
  Pi Camera Module 3, confirmed hardware) as well as `--camera-index`
  (a USB webcam, dev-machine fallback for testing without the Pi):
  ```bash
  python detection_worker.py --picamera
  ```
  `picamera2` isn't a normal pip package — install it on the Pi via
  `sudo apt install -y python3-picamera2` (it needs the system
  `libcamera` stack, which pip can't provide).

## 6. What's still a real gap

1. **Bench verification, not yet done**: ESC neutral-throttle point and
   steering sign (see `PROTOCOL.md`) — both need a physical test with
   the wheels off the ground before a real driving attempt.
2. **GPS baud rate to the NEO-6M** is set to 9600 in the firmware (the
   module's default) but wasn't confirmed by the hardware team — if GPS
   data never arrives, check this first.
3. **Camera FPS at the resolution actually used** hasn't been
   benchmarked on this specific unit yet — do this before the live demo,
   not during it.
4. **No real obstacle map.** A* currently consumes a hand-typed
   obstacle list. The plan for the hardware demo is a one-time
   pre-survey of the real obstacle field, in the same
   `CircleObstacle`/`BoxObstacle` format `path_planning.py` already
   expects — a manual measurement task, not code.
5. **Real-time obstacle sensing** (camera-based or a range sensor +
   VFH) is not needed for the pre-surveyed-map demo scope, but remains
   the honest next step if the rover ever needs to handle an obstacle
   that wasn't in that survey.

---

## 7. Honest summary of what a clean run through Sections 1–5 actually proves

- The navigation math is portable and correct on the Pi's real hardware/OS — not just the dev machine.
- The dashboard and YOLO inference both run natively on the Pi at usable speed.
- The full GPS → bearing → Ackermann-controller → ESP32 chain is real code end-to-end, not placeholders — it will actually attempt to drive the rover once the ESP32 firmware is flashed and the bench checks (item 1 above) pass.
- Detection no longer requires the dashboard to be running, and reads the real CSI camera.
- **What's not yet proven**: that the bench checks (ESC neutral point, steering sign) are correct, that the GPS baud rate is right, and that the camera hits the FPS target — all three are fast to check but haven't been checked yet. Do them before the first real driving attempt, not after something drives in the wrong direction.
