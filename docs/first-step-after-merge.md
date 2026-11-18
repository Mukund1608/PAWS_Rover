# First step after the merge: set up `testing-1` on the Pi

Do this once, then run the tests in [ROVER_TESTS.md](ROVER_TESTS.md). Stop at the
first step that fails.

## Before you start

- Clear floor area, a hand on the drive power switch, pump power **disconnected**
  (unintended motor movement during pump operation is still unresolved).
- **Do not reflash the ESP32 from this branch.** `esp32_firmware/.../paws_rover_firmware.ino`
  here still says `SERVO=26` (and the wiring docs say GPIO26), but the rover's
  steering signal was moved to **GPIO18**. Until the hardware team pushes their
  change, this branch's firmware source is out of date for the steering pin.
  The tests do not need a reflash.

## 0. Get the branch onto the Pi (release folders)

On the Pi, `/home/sdp/paws-rover` is a symlink to a release folder under
`/home/sdp/paws-releases/`, and it is not a git checkout. Files that are not in
git (audio models, `yolov8n.pt`, the compiled firmware images, extra docs) live
only in that release, so make the new release as a **copy of the current one**,
put the branch on top, then repoint the link. Never `--delete`.

```bash
git clone --depth 1 --branch testing-1 https://github.com/Mukund1608/PAWS_Rover.git /tmp/testing-1
cp -a /home/sdp/paws-releases/2026-10-16-s3 /home/sdp/paws-releases/2026-11-18-testing-1
rsync -a --exclude .git /tmp/testing-1/ /home/sdp/paws-releases/2026-11-18-testing-1/paws-rover/
sudo systemctl stop paws-rover.service
ln -sfn /home/sdp/paws-releases/2026-11-18-testing-1/paws-rover /home/sdp/paws-rover
```

(Change `2026-10-16-s3` to the release the link points at now: `ls -l /home/sdp/paws-rover`.
If the Pi has no internet, clone on another machine and copy the folder over.)

Roll back by pointing the link at the old release again:
`ln -sfn /home/sdp/paws-releases/2026-10-16-s3/paws-rover /home/sdp/paws-rover`.

## 1. Free the hardware, and enter the environment

`paws-rover.service` (the dashboard) owns the camera and the ESP32 serial port, so
it must stay stopped while the tests run (step 0 stopped it). Every script then
runs from `nav/` in the venv:

```bash
cd /home/sdp/paws-rover/nav
source /home/sdp/paws-venv/bin/activate
```

Start the dashboard again when you are finished:
`sudo systemctl start paws-rover.service`.

The venv needs system site packages (camera and Hailo). The `.tflite` audio
models must be in `nav/audio_models/` (git ignores them; only audio needs them).

## 2. Run the tests

Go to [ROVER_TESTS.md](ROVER_TESTS.md): node 0 (preflight), then nodes 1, 2, 3.
Optional bench check first, wheels off the ground: `python scripts/motor_driver.py`.
