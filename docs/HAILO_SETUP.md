# Using the Hailo AI HAT for detection

The detector (YOLO) is the only heavy neural network in the project, and it
used to run on the Pi's **CPU**. It now runs on the **Hailo AI HAT by
default**, after checking that the HAT gives the right answers. Everything
else (the avoidance logic, the lawnmower plan, the drawing) is light and stays
on the CPU.

## What happens when a detection script starts

This applies to `obstacle_demo.py`, `lawnmower_with_detection.py`,
`eval_detection.py` and `detection_worker.py`. They all load the model
through `scripts/detector_backends.py`. With no settings (`PAWS_BACKEND=auto`):

1. **No HAT found** (a laptop, or the HAT's software isn't there): it prints
   `[detector] CPU backend (no Hailo AI HAT found)` and uses the CPU, exactly as
   before.
2. **A HAT is found:** it loads a compiled YOLOv8 model onto it. Each `.hef`
   is compiled for one chip (Hailo-8L or Hailo-8), so it tries the ones in
   `/usr/share/hailo-models` in turn until one loads.
3. **Self-check.** This code could not be tested on a real HAT when it was
   written, and a wrong box format wouldn't raise an error: the HAT would just
   return wrong boxes, and the rover steers from those boxes. So before
   trusting the HAT, it runs a sample photo (the bus photo that ships with
   `ultralytics`) through both the HAT and the CPU model. It uses the HAT
   **only if it finds the CPU's confident detections** (same class, boxes
   overlapping). This takes a few seconds at startup.
   - Pass: `[detector] Hailo AI HAT backend: <model>.hef (self-check passed: ...)`
   - Fail: `[detector] Not using the Hailo AI HAT (... self-check failed ...); using the CPU model.`
4. **If the HAT fails later** (a HailoRT error, an unexpected output format),
   it prints one warning and carries on with the CPU model instead of crashing.

So you never need to do anything to turn it on. If the first line of a demo
says "Hailo AI HAT backend", it's running on the HAT.

## Settings (environment variables; none are needed)

| Variable | Meaning |
|----------|---------|
| `PAWS_BACKEND=cpu` | Never touch the HAT (a quick way back to the old behaviour). |
| `PAWS_BACKEND=hailo` | HAT only, fail loudly, no self-check (used by `hailo_check.py`). |
| `PAWS_HAILO_VALIDATE=0` | Skip the self-check in `auto` mode (not advised). |
| `PAWS_HEF=/path/model.hef` | Use this compiled model instead of searching. |
| `PAWS_HAILO_CHECK_IMAGE=/path/photo.jpg` | Use a different photo for the self-check. |

## On the Pi, step by step

1. **Install the HAT's software, if it isn't already**, and reboot:
   ```bash
   sudo apt update && sudo apt install -y hailo-all
   sudo reboot
   ```
2. **Check the Pi sees the HAT** and which chip it is:
   ```bash
   hailortcli fw-control identify
   ls /usr/share/hailo-models
   ```
   You should see some `yolov8*.hef` files.
3. **Make sure the venv can see the HAT's Python package.** `hailo_platform`
   is installed system-wide by apt (like `picamera2`), so the venv must be
   created with `--system-site-packages` (`HARDWARE_DEPLOYMENT.md` 1.3). If the
   HAT is present but the package isn't visible, the script says so.
4. **Run a demo as usual** and read the first lines (above).
5. **For the full detail**, run `python scripts/hailo_check.py` (from
   `PAWS_Rover/nav`). It prints what the CPU and the HAT each found, how well
   they agree, and **the speed of each** (the number for your slides). Send
   back its output.

## Good to know

- **The self-check catches a wrong HAT, not a perfect one.** It's a safety net
  against whole classes of mistakes (transposed or shifted boxes, wrong
  classes, wrong scale) on a standard photo. It isn't a full validation, so
  still watch the live view (`OBSTACLE_DEMO.md`) the first time the HAT is
  on.
- **The HAT runs a different model.** The installed set is YOLOv8s from
  Hailo's model zoo (larger than our `yolov8n.pt`), so detections differ a
  little from the CPU path. **Re-run the confusion matrix with whichever
  backend you demo with** and say which one on the slide.
- **Same class names**, so the obstacle and pet lists work unchanged. The
  HAT's own post-processing has a confidence floor; our `--conf` 0.35 is
  applied on top.
- **One process at a time.** Don't run two detection scripts at once. They'd
  contend for the HAT (and the camera can only be opened once anyway).
- **Memory:** the self-check loads the CPU model briefly. After it, the CPU
  model is only reloaded if the HAT fails mid-run.

## Troubleshooting

- **`[detector] CPU backend (no Hailo AI HAT found)` on the Pi:** the Pi can't
  see the HAT. Do steps 1-3, and ask the hardware engineer to check it's
  seated.
- **`hailo_platform isn't installed`:** step 1, and check step 3.
- **`no YOLOv8 .hef found`:** the `hailo-all` package didn't install the
  models; set `PAWS_HEF` to a compiled YOLOv8 `.hef` for your chip.
- **`HEF is not compatible` / fails to configure:** the `.hef` was compiled
  for the other chip. The code tries the next one; if all fail, get the
  right one from Hailo's model zoo.
- **`self-check failed`:** the HAT's detections didn't match the CPU's.
  You're safely on the CPU. Run `hailo_check.py` and send the full output.
