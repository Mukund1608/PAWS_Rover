# Lawnmower circuit + camera detection (`lawnmower_with_detection.py`)

> **Later test.** Run it only after nodes 1-3 in [../ROVER_TESTS.md](../ROVER_TESTS.md)
> pass. The script lives in `nav/scripts/later_tests/`.

One script that drives the snake-shaped lawnmower pattern **and** watches
the camera for obstacles and pets while it does. It's the combination of
`lawnmower_circuit.py` (the movement) and `obstacle_demo.py` (the detection).
The front sonar is used only as one more reason to wait (see "Rover limits" below).

## What it does, exactly

- **Drives the snake:** straight strips joined by U-turns that alternate left
  and right, from timed throttle/steering commands (open-loop: no GPS, no
  position feedback).
- **Path clear:** keeps going.
- **Obstacle in the way: it STOPS AND WAITS. It does not swerve.** The plan's
  clock pauses while it's stopped, so when the obstacle moves away it carries
  on from exactly the spot it stopped at, and the pattern still gets its full
  driving time.
- **Waits at most `--max-wait-s` (default 15 s).** If the obstacle never moves
  (a chair, say), it gives up, stops, and ends the run. It doesn't go home or
  route around.
- **A pet gets close:** it stops and ends the run ("pet found").
- **Dry run by default.** The camera, detection, live view and the plan's
  clock all run, but no motor command is sent. Nothing moves until you add
  `--drive`.

### Why it doesn't swerve

The plan is a list of timed moves. If the rover steered around a chair, it
would end up somewhere the rest of the timed moves don't expect, and every
later strip would be in the wrong place. Pausing and resuming keeps the
pattern intact. (`obstacle_demo.py` does swerve, but it has no pattern to
keep.)

### What counts as "in the way"

It uses the same rule as `obstacle_demo.py`: an obstacle whose box bottom is
below the yellow **avoid line** (`--near-start`, closeness 0.62 by default)
**and** that overlaps the strip straight ahead of the camera. Things well off
to the side don't pause it. Because it stops at the avoid line rather than at
the last moment, it stops earlier than `obstacle_demo.py` would.

## Caveats, read these before driving

**What it can't see**
- The camera only knows COCO classes: chairs, tables, couches, benches,
  people, potted plants, backpacks, suitcases, bicycles, vehicles and a few
  more (`--obstacle-classes`). It is **blind to walls, cardboard boxes,
  cones, trees, rocks, tall grass** and anything else, and the rover will
  drive into them. The front sonar only sees straight ahead, low down. Use
  furniture and people as the obstacles.
- **It only looks straight ahead.** During a U-turn the rover curves, and the
  camera doesn't see the side the arc is heading into. An obstacle off to
  that side can be missed until the rover has already turned toward it.
- A table is the `dining table` class, and a low camera often sees only its
  legs. Test before relying on it.

**Open-loop pattern**
- There is no position feedback, so the snake drifts, and every timing
  (`--turn-s`, `--strip-s`, `--spacing-s`) is an **untuned guess**. Tune the
  U-turn first with `lawnmower_circuit.py --strips 2`
  (`HARDWARE_DEPLOYMENT.md` Step 3).
- Stopping mid-turn, then resuming, adds drift: the rover coasts a little when
  it stops. Expect the pattern to look rougher after a pause.
- It can't reverse, so a blocked rover waits; it never backs out.

**Camera and speed**
- **Stop the team interface first.** The camera can only be opened by one
  process at a time.
- **Check the colours** in the live view (hold up something red). picamera2's
  `"RGB888"` is B,G,R-ordered; if red looks blue, run with `--swap-rb`, and
  tell us, because `detection_worker.py` would then need flipping back.
- **The avoid and stop lines must be tuned** for the camera's mounting
  (`OBSTACLE_DEMO.md` Step 2). The defaults are guesses; "closeness" is a
  distance proxy (where the box bottom sits in the frame), not metres.
- **It reacts at the detection speed.** The Pi's real FPS is still unmeasured
  (the earlier "20-30 FPS" was the camera feed, not YOLO). Keep the throttle
  low until you've seen the FPS in the live view's banner. If detection ever
  stalls for more than a second, the ESP32 stops the motors by itself.
- Detection can miss things (a low-confidence chair, a bad angle, motion
  blur). It reduces collisions; it does not prevent them.

**Safety**
- Clear area, a hand on the power switch, and nothing fragile or alive in the
  path. Ctrl+C stops it immediately. It counts down 3 s before moving and
  stops itself after `--max-seconds` (default 300).
- The front sonar (4 in off the floor) is the only thing that can see a wall or
  box, and only straight ahead. Don't count on anything else.

## Before you start

- Pi on the `hardware-deployment` branch, venv active, `picamera2` installed,
  YOLO weights at `paws-dashboard/yolov8n.pt` (`HARDWARE_DEPLOYMENT.md`
  section 1).
- Team interface stopped (camera free).
- Run everything from `PAWS_Rover/nav`.

## Run it, in this order

**1. Dry run: no motors, check the logic.**
```bash
python scripts/later_tests/lawnmower_with_detection.py
```
Open `http://<pi-ip>:8081` on a laptop (`hostname -I` on the Pi gives the IP).
The banner shows `RUNNING` with the current segment and progress, `PAUSED`
when something is in the way, and `PET FOUND` if a pet gets close. Check:
- the colours are right (see the caveat above);
- walking a chair into the middle of the view flips it to `PAUSED`, and
  pulling it away flips it back to `RUNNING` with the plan's progress
  unchanged;
- a chair held to the far side doesn't pause it.

**2. Short live run, nothing in the way.**
```bash
python scripts/later_tests/lawnmower_with_detection.py --strips 2 --drive
```
Confirms the snake runs with the camera on. If the U-turn doesn't come around
cleanly, adjust `--turn-s` (the same flags as `lawnmower_circuit.py`).

**3. Live run with an obstacle.** Same command. Place a chair in the middle of
the first strip, well ahead. Expected: the rover stops **before** reaching it
and stays stopped. Move the chair away: it carries on from where it stopped.
Then leave the chair there: after 15 s it gives up and ends the run.

**4. Full pattern.**
```bash
python scripts/later_tests/lawnmower_with_detection.py --drive
```

## Rover limits (from the ESP32 firmware, see `esp32_firmware/PROTOCOL.md`)

- **Throttle is capped at 0.20** on both the Pi and the ESP32. Asking for more
  prints a notice and uses 0.2. The default timings were guessed at 0.3, so the
  strips are shorter and the quarter-turns rotate less than planned: re-tune
  `--strip-s` and `--turn-s` at 0.2.
- **Forward motion needs a fresh sonar echo at least 40 cm away.** Otherwise the
  firmware zeroes the command with no error. With `--drive` this script:
  - waits up to 3 s for a sonar reading at startup and **will not start** without one;
  - pauses (like any obstacle) when sonar is missing or sees something within
    50 cm, and resumes when it clears, giving up after `--max-wait-s`;
  - treats a forward command that comes back zeroed as blocked too, so the
    plan's clock never runs on a rover that is not moving.
- A dry run does not touch the ESP32 or the sonar.
- `paws-rover.service` (the dashboard) owns the camera and the serial port: stop
  it first with `sudo systemctl stop paws-rover.service`.

## Useful flags

| Flag | Default | What it does |
|------|---------|--------------|
| `--drive` | off | actually send motor commands |
| `--strips`, `--strip-s`, `--turn-s`, `--spacing-s` | 4, 3.0, 1.5, 0.0 | the snake's shape and timing (untuned) |
| `--throttle`, `--steer`, `--first-turn` | 0.2, 30, left | speed (the rover caps it at 0.2), turn lock, which way the first U-turn goes |
| `--near-start`, `--near-stop` | 0.62, 0.85 | closeness where an obstacle makes it pause (tune these) |
| `--pet-stop-closeness` | 0.75 | closeness where a pet ends the run |
| `--max-wait-s` | 15 | how long to wait for a blocked path before giving up |
| `--max-seconds` | 300 | hard cap on the whole run |
| `--swap-rb` | off | fix red/blue if the live view's colours are wrong |
| `--camera-index N` | | use a USB webcam instead of the Pi camera (for testing off the rover) |
| `--stream-port` | 8081 | live view port (0 turns it off) |
| `--verbose` | off | print a status line every frame |

## Troubleshooting

- **Camera busy / "Pipeline handler in use":** another process holds the
  camera. Find it with
  `ps aux | grep -E "python|rpicam|libcamera" | grep -v grep` and stop it.
- **It pauses for no reason:** something is above the avoid line. Check the
  live view; if it's a false detection or the line is set too high, raise
  `--near-start`.
- **It doesn't pause for a chair:** lower `--near-start` (the chair's bottom
  edge is below the yellow line only once it's close), or check the chair is
  being detected at all.
- **Can't reach the live view:** use the Pi's IP (not `localhost`), the same
  Wi-Fi as the laptop, and port 8081.
- **`ModuleNotFoundError: picamera2`:** it's an apt package, and the venv
  needs `--system-site-packages` (`HARDWARE_DEPLOYMENT.md` 1.3 and 1.7).

## What to send back

1. The FPS shown in the live view's banner.
2. Whether the colours were right.
3. Whether a chair in the first strip made it stop before reaching it, and
   roughly how far away it stopped.
4. Whether it resumed correctly when the chair moved, and gave up when it
   didn't.
5. How the snake looked: did the U-turns come around, and how far did the
   pattern drift?
6. Any obstacle it missed.

## How it was tested

Only with a fake camera, model and motor driver (clear run, pause then resume
keeping the plan's full driving time, a mid-range obstacle pauses instead of
swerving, give-up on a permanent blocker, a close pet ends the run, a dry run
sends nothing, and a detection error pauses that cycle). It has **not** been
run on the rover.
