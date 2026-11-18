# Integrating audio (and ultrasonic) into the video detection

A guide for the teammate who is plugging the audio detector, and the
ultrasonic sensor, into the camera pet/obstacle detection. The detection
code is already on `hardware-deployment`; you build on it directly.

## What's already there

- **`nav/scripts/obstacle_demo.py`**: camera + YOLO pet/obstacle detection
  that decides drive / swerve / stop, with a live view. **Dry run by default**
  (no motor commands unless you pass `--drive`). Run order and flags:
  `nav/OBSTACLE_DEMO.md`.
- **`nav/scripts/later_tests/lawnmower_with_detection.py`**: the same detection while the
  rover drives the lawnmower pattern. When something blocks the path it stops
  and pauses the plan, then resumes. Instructions:
  `nav/LAWNMOWER_WITH_DETECTION.md`.
- **`nav/paws_nav/obstacle_avoidance.py`**: the pure decision logic (tested).

These scripts are camera-only today. Neither has been run on the rover yet
(they've been tested with fakes, on photos, and with a phone camera), so treat
FPS and distances as unmeasured.

Environment: the video code needs `ultralytics`/`torch`/`Pillow`. On the Pi,
see `nav/HARDWARE_DEPLOYMENT.md`. Tests: `cd nav && python -m pytest tests -q`
(82 pass).

## The per-frame loop, and where new inputs go

In `obstacle_demo.py` `main()`:

```
frame = camera.read()
pets, obstacles = detect(model, frame, ...)          # ~line 370: YOLO
command = decide(avoider, pets, obstacles, ...)      # ~line 377: drive / swerve / stop / PET FOUND
motor_driver.send_motor_command(command.throttle, command.steering_deg)   # only with --drive
stream.publish(annotate(frame, pets, obstacles, command, ...))           # live view banner
```

`lawnmower_with_detection.py` has the same shape (`od.detect()` then
`od.decide()`, ~line 189) and **reuses `obstacle_demo`'s functions**, so a
change inside `decide()` or `annotate()` applies to both scripts. A new
sensor *read* has to be added to **both loops**, so put it in one helper
function that both call rather than pasting it twice.

**Both ultrasonic and audio go between `detect()` and `decide()`** and
should reach `decide()` as optional arguments with defaults, so the existing
calls keep working:

- **Ultrasonic** gives distances. The natural fit is to turn each reading
  into an `Obstacle` (see `paws_nav/obstacle_avoidance.py`: a left/right
  bearing and a "closeness" from 0 to 1) and pass the list in as extra
  obstacles. **Stale or missing ultrasonic data should stop the rover**
  (a dead sensor looks identical to a clear path). Its `no echo` reading
  means nothing seen, not necessarily nothing there.
- **Audio** is a cue, not a distance. Options, safest first:
  1. **Display only.** Add a line to the live view banner in `annotate()`.
  2. **A pet cue**, e.g. a bark heard means "pet nearby": slow down or
     treat it like a pet detection.
  3. **Its direction**, if the audio code estimates one, to bias steering.

  **Stale audio should be treated as no audio** (not as a stop), and it must
  never override an obstacle stop.

## Working in parallel without conflicts

Both of you will touch `decide()`, the loops and `annotate()`, which is
where merge conflicts happen. To keep it painless:
- Put each sensor's logic in its **own small module** (for example
  `nav/paws_nav/ultrasonic.py` and `nav/paws_nav/audio_cue.py`, pure Python
  with unit tests in `nav/tests/`), and keep the hardware reading in
  `nav/scripts/`.
- Touch the shared loops and `decide()` as little as possible (an optional
  argument and one call each).
- **Agree who pushes first**; the second pulls and re-applies on top.
- Pull before you push, and don't force-push.

## Things to sort out for the audio side

1. **What does the audio code output?** A label (bark / whine / other), a
   confidence, a direction, a timestamp?
2. **Which device does it read?** The rover's I2S microphone is wired to the
   Pi, and only one process can own that device. Does audio run in its own
   process or inside the video loop? If it's separate, send results to the
   video loop over a small local channel (a queue or localhost UDP).
3. **CPU.** YOLO already uses most of the Pi's CPU, and its real speed there
   is unmeasured. How heavy is the audio model, and how often does it run?
4. **Dependencies.** Anything beyond `requirements.txt` (the Pi installs
   `picamera2` via `apt`, so list apt packages separately).
5. **Latency** from sound to result.
6. **Tested on the Pi's microphone**, or only on recorded files?

## Testing without the rover

- `obstacle_demo.py` runs as a **dry run** by default, and `--image photo.jpg`
  runs a single image through it. The phone works as a camera via
  `--camera-index 0` (see `OBSTACLE_DEMO.md`).
- Test the sensor logic with fakes in `nav/tests/` first (a fake audio result,
  a fake ultrasonic reading), as the existing tests do.

## Caveats

- The camera can only be opened by one process at a time, so the team's camera
  interface has to be stopped when this runs.
- Don't commit large audio models or recordings into the repo without
  checking with the team.
