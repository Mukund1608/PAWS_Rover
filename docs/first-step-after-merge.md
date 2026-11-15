# First step after the merge: bring-up checklist for `testing-1`

Do these in order, on the rover, and stop at the first step that fails. Nothing on
this branch has run against the real firmware yet, so treat this as a bring-up,
not a test. Send the results back (last section).

## Before you start

- Clear floor area, a hand on the drive power switch, pump power **disconnected**
  (unintended motor movement during pump operation is still unresolved).
- Steps 1-3 are done with the wheels **off the ground**.
- All commands run from the `nav` folder, using the venv from the service files
  (paths are the ones in `deploy/systemd/`; change them if yours differ):

```bash
cd /home/sdp/paws-rover/nav
source /home/sdp/paws-venv/bin/activate
```

## 0. Get the branch and free the hardware

```bash
git fetch https://github.com/Mukund1608/PAWS_Rover.git testing-1
git checkout FETCH_HEAD        # or check out testing-1 however you normally do
sudo systemctl stop paws-rover.service
```

`paws-rover.service` (the dashboard) owns the camera and the ESP32 serial port.
Any script below fails with "cannot open ESP32" or a camera error while it runs.
Start it again at the end: `sudo systemctl start paws-rover.service`.

Also needed on the Pi: the venv created with system site packages (camera and
Hailo), and the `.tflite` audio models copied into `nav/audio_models/` (git
ignores them; only the audio demo needs them).

## 1. Is the sonar alive?

```bash
python scripts/esp32_link.py
```

Watch the printed `sonar_cm`. It must be a number and must change when you put a
hand in front of the sensor. **If it is `None`, stop here:** the firmware refuses
all forward motion without a fresh sonar echo of at least 40 cm, and every
script below will refuse to start or stop with a message about the sonar.

## 2. Bench check of the motors

```bash
python scripts/motor_driver.py
```

Wheels off the ground. Throttle 0 must not spin the motor, and positive steering
must steer right. Note that throttle is capped at 0.2 by the firmware, so the
0.3 steps in this bench test run at 0.2.

## 3. Camera and detector, no motors

```bash
python scripts/obstacle_demo.py
```

No `--drive`, so nothing moves. Open the live view at `http://<Pi IP>:8081`
(`hostname -I`). Check:

- the first `[detector]` line: `Hailo AI HAT backend ... self-check passed` or
  `Not using the Hailo AI HAT ... using the CPU model` (both are fine; record which);
- the FPS in the banner;
- the colours (if red looks blue, add `--swap-rb`);
- a chair or person gets a box and a sensible state (CLEAR / AVOIDING / STOP).

Optional: `python scripts/hailo_check.py` prints CPU-vs-HAT speeds.

## 4. Lawnmower with detection, dry run

```bash
python scripts/lawnmower_with_detection.py
```

Still no motor commands. Confirm the plan prints with throttle 0.20 and the live
view shows RUNNING, and PAUSED when you walk in front of the camera.

## 5. Drive the box

```bash
python scripts/box_test.py
```

Floor now, hand on the power. The timings were guessed at 0.3 throttle and the
rover is capped at 0.2, so expect shorter legs and under-rotated turns. That is
tuning, not a fault. If it stops with "The ESP32 is not applying forward
throttle", the sonar is missing or something is within 40 cm; go back to step 1.

## 6. Lawnmower with detection, driving

```bash
python scripts/lawnmower_with_detection.py --strips 2 --drive
```

It waits up to 3 s for the sonar and will not start without it. It pauses when
the camera sees an obstacle or the sonar sees something within 50 cm, resumes
when clear, gives up after 15 s blocked, and ends the run if it gets close to a
pet. Try one chair in the path and one person walking in front.

## 7. Put things back

```bash
sudo systemctl start paws-rover.service
```

## Send these back

- Sonar: did `sonar_cm` show numbers and track a hand? Typical readings?
- The `[detector]` line and the FPS from step 3.
- Anything printed in red or any error text, copied exactly.
- Box test: did it complete, and roughly how square was it (a photo or a few
  words: legs too short, turns too small, drifting left or right)?
- Lawnmower run: did it pause for the chair/person and resume? Did it stop on a pet?
- The numbers needed to tune the swerve (when the rover runs reliably): speed at
  throttle 0.2 (metres per second over a measured 3 m), turning circle width at
  full left and full right, stopping distance, camera tilt.
