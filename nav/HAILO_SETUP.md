# Using the Hailo AI HAT for detection

The detector (YOLO) is the only heavy neural network in the project, and it
was running on the Pi's **CPU**. This makes it run on the Hailo AI HAT
instead. Everything else (the avoidance logic, the lawnmower plan, the
drawing) is light and stays on the CPU.

## What changed

`scripts/detector_backends.py` provides a `YOLO(...)` that works as a drop-in
for ultralytics', so **every detection script uses it with no other
changes**: `obstacle_demo.py`, `lawnmower_with_detection.py`,
`eval_detection.py` and `detection_worker.py`.

Which backend runs is chosen by an environment variable:

| `PAWS_BACKEND` | What happens |
|----------------|--------------|
| `cpu` (default) | The Ultralytics model on the CPU, exactly as before. |
| `auto` | Use the HAT if it works; otherwise print why and use the CPU. |
| `hailo` | Use the HAT or fail loudly (for testing). |

**It's off by default on purpose.** This code was written against HailoRT's
Python API and tested here only against a stand-in for it. It has never run on
the real HAT. So the Pi needs to prove it works first (below), and then you
flip one variable.

If the HAT fails partway through a run (a HailoRT error, an unexpected output
format), it prints one warning and carries on with the CPU model instead of
crashing.

## On the Pi, step by step

1. **Install the HAT's software, if it isn't already**, and reboot:
   ```bash
   sudo apt update && sudo apt install -y hailo-all
   sudo reboot
   ```
2. **Check the Pi sees the HAT** and which chip it is (Hailo-8L or Hailo-8):
   ```bash
   hailortcli fw-control identify
   ls /usr/share/hailo-models
   ```
   You should see some `yolov8*.hef` files. Each is compiled for one chip, and
   the code tries them in turn until one loads.
3. **Make sure the venv can see the HAT's Python package.** `hailo_platform`
   is installed system-wide by apt (like `picamera2`), so the venv must be
   created with `--system-site-packages` (`HARDWARE_DEPLOYMENT.md` 1.3).
4. **Run the check** (about a minute, from `PAWS_Rover/nav`):
   ```bash
   python scripts/hailo_check.py
   ```
   It runs a sample photo through the CPU and through the HAT, checks they
   agree on the confident detections, and times both. It ends with
   `RESULT: PASS` or `RESULT: FAIL`.
5. **If it passes, switch on:**
   ```bash
   export PAWS_BACKEND=auto
   ```
   Then run the demos as usual. The first lines should say
   `[detector] Hailo AI HAT backend: <model>.hef`. Add the export to the
   shell you run the demo from, or put it in `~/.bashrc`.
6. **Send back** the `hailo_check.py` output (the speeds, and anything odd).

**If it fails:** nothing is broken. You're still on the CPU. Send the full
output, which shows what the HAT returned.

## Good to know

- **The HAT runs a different model.** The installed set is YOLOv8s from
  Hailo's model zoo (larger than our `yolov8n.pt`), so detections differ a
  little from the CPU path. **Re-run the confusion matrix with whichever
  backend you demo with** and say which one on the slide.
- **Same class names**, so the obstacle and pet lists work unchanged. The
  HAT's own post-processing has a confidence floor; our `--conf` 0.35 is
  applied on top.
- **Speed**: expect a large speed-up over the CPU. The real number is what
  `hailo_check.py` prints, and it includes resizing and decoding.
- **One process at a time.** Don't run two detection scripts at once. They'd
  contend for the HAT (and the camera can only be opened once anyway).
- **Pick a model by hand** with `PAWS_HEF=/path/to/model.hef`.

## Troubleshooting

- **`hailo_platform isn't installed`:** step 1, and check step 3.
- **`no YOLOv8 .hef found`:** the `hailo-all` package didn't install the
  models; set `PAWS_HEF` to a compiled YOLOv8 `.hef` for your chip.
- **`HEF is not compatible` / fails to configure:** the `.hef` was compiled
  for the other chip. The code tries the next one; if all fail, get the
  right one from Hailo's model zoo.
- **Detections look wrong or shifted on the HAT:** `hailo_check.py` should
  have failed. Don't use the HAT until it passes.
