# Pet + Obstacle Detection Demo (Raspberry Pi)

`scripts/obstacle_demo.py` runs the camera, detects pets and obstacles with
the COCO YOLO model, and steers the rover away from obstacles. One process
owns the camera, and it serves an annotated live view you can open in a
laptop browser.

## What it can and can't see

- **Pets:** `dog`, `cat`.
- **Obstacles (default list):** chair, couch, bench, dining table, potted
  plant, bed, person, backpack, suitcase, bicycle, motorcycle, car, truck,
  bus, fire hydrant, parking meter. Change it with `--obstacle-classes`.
- **It is blind to everything else:** walls, cardboard boxes, cones, trees,
  rocks, tall grass. The rover will drive straight into them. There is no
  ultrasonic sensor yet. For the demo, use furniture and people as the
  obstacles.
- A table is only the `dining table` class, and a low camera often sees just
  its legs. Test it before relying on it.

## How it decides

For each obstacle it works out a **bearing** (left/right of the camera axis)
and a **closeness** from 0 (far) to 1 (at the rover's nose), taken from how
low the bottom edge of its box sits in the frame. It then:

1. ignores anything with closeness below `--near-start`;
2. if one is in the rover's path, picks the nearest clear heading and
   steers toward it, at reduced speed, and keeps swerving for ~0.8 s after
   the obstacle leaves the view (the camera turns with the rover);
3. **stops** if an obstacle with closeness above `--near-stop` is in the
   path, or if there is no clear gap. The rover can't pivot or reverse
   here, so it holds until the way clears;
4. **stops and holds if a pet gets close** (`--pet-stop-closeness`).

## Before you start

- **Stop the team interface first.** The camera can only be opened by one
  process. If it's still running, you'll get "Pipeline handler in use".
- Pi on the `hardware-deployment` branch, venv active, `picamera2` installed
  (see `HARDWARE_DEPLOYMENT.md` 1.3 and 1.7), YOLO weights in
  `paws-dashboard/yolov8n.pt`.
- Run everything from `PAWS_Rover/nav`.

## Step 1: dry run (no motors)

```bash
python scripts/obstacle_demo.py
```

This never sends a motor command, so the ESP32 doesn't need to be connected.
Open `http://<pi-ip>:8081` in a laptop browser (`hostname -I` on the Pi gives
the IP). Check these three things:

1. **Colours are right.** Hold up something red. If it looks blue, stop and
   re-run with `--swap-rb`, and tell us, because the detection worker needs
   the same fix.
2. **Detections look right.** A chair should get a red box, a dog photo a
   green one. Each box shows `label confidence c=closeness`.
3. **The banner reacts.** Walk a chair toward the camera and watch the state
   change CLEAR → AVOIDING → STOP.

## Step 2: tune the two lines

The live view draws a yellow **avoid line** and a red **stop line**.
Closeness is the bottom edge of the box divided by the frame height, so an
obstacle starts mattering when its bottom edge crosses the yellow line and
forces a stop when it crosses the red one. How far away that is depends on
how the camera is mounted, so tune it:

1. Put a chair at the distance where the rover should **start** swerving
   (roughly 1.5-2 m). Read its `c=` value on the box.
2. Put it where the rover should **stop** (roughly 0.7-1 m) and read `c=`
   again.
3. Re-run with those numbers:

```bash
python scripts/obstacle_demo.py --near-start 0.62 --near-stop 0.85
```

(`0.62` and `0.85` are the defaults, so put in your own values.)

## Step 3: drive

Same safety rules as the box test: clear area, someone with a hand on the
power switch, and only furniture or people as obstacles.

```bash
python scripts/obstacle_demo.py --drive
```

It counts down 3 seconds, then drives at throttle 0.25 and stops itself
after 120 s (`--max-seconds`). Ctrl+C stops it immediately, and the ESP32
also stops the motors if commands stop for 1 s. Start with the chair
**well off to one side** of the path, then move it into the path. For a
slower or faster run: `--throttle 0.2`.

## Useful flags

| Flag | Default | What it does |
|------|---------|--------------|
| `--drive` | off | actually send motor commands |
| `--near-start` / `--near-stop` | 0.62 / 0.85 | closeness where obstacles matter / force a stop |
| `--pet-stop-closeness` | 0.75 | closeness where a pet makes the rover stop |
| `--throttle` | 0.25 | cruise throttle |
| `--hfov` | 66 | camera field of view, in degrees (102 for the Wide module) |
| `--conf` | 0.35 | detection confidence floor |
| `--imgsz` | 640 | YOLO input size (960 sees smaller/farther things, runs slower) |
| `--swap-rb` | off | fix red/blue if colours look wrong |
| `--stream-port` | 8081 | live view port (0 turns it off) |
| `--verbose` | off | print a status line every frame |
| `--image FILE` | | run one image through the pipeline (no camera) |

## Troubleshooting

- **Camera busy / "Pipeline handler in use"**: the interface (or another
  process) holds the camera. Find it with
  `ps aux | grep -E "python|rpicam|libcamera" | grep -v grep` and stop it.
- **Can't reach the live view**: use the Pi's IP (not `localhost`), the same
  Wi-Fi network as the laptop, and port 8081.
- **Rover swerves the wrong way**: the steering sign was confirmed in the
  bench test, so first check the picture isn't mirrored; if it really is
  backwards, tell us rather than editing the controller.
- **Stops too early or too late**: tune `--near-start` / `--near-stop`
  (Step 2).
- **Low FPS**: the loop runs at the detection speed. Check the Pi isn't also
  running the team interface's stream (it competes for CPU).
- **`ModuleNotFoundError: picamera2`**: apt package, plus a venv created
  with `--system-site-packages`.

## Known limits

- Camera only: no ultrasonic yet, and no sense of true distance (closeness
  is a proxy that depends on the camera mount).
- A swerve is reactive. There's no map, so the rover forgets an obstacle a
  moment after it leaves the view.
- It can't reverse, so a blocked path means stop and wait, not back out.
- The loop runs at the detection speed, so a slow FPS means slow reactions.
  Keep the throttle low until FPS is known.
