# testing-1: the common starting point

This branch starts from Shashwat's rover repo (`shashwat3115/PAWS-Rover-Code`,
commit `a2e425b`). For anything hardware related his files are the source of
truth: firmware, pin map, Pi link, wiring docs, flasher, systemd units,
`rover_dashboard.py` and the sonar code (`paws_nav/ultrasonic.py`, validated on
the rover).

On top of that, this branch adds the navigation work from Mukund's
`hardware-deployment` branch (commit `6b3868c`):

| Added | Where |
|---|---|
| Hailo AI HAT detector backend with startup self-check | `nav/scripts/detector_backends.py`, `hailo_check.py`, `nav/paws_nav/detection_geometry.py`, `docs/HAILO_SETUP.md` |
| Lawnmower sweep + pet/obstacle detection in one process | `nav/scripts/lawnmower_with_detection.py`, `docs/LAWNMOWER_WITH_DETECTION.md` |
| Audio-enabled obstacle demo (John) | `nav/scripts/obstacle_demo_w_audio.py`, `audio_processing.py`, `docs/AUDIO_INTEGRATION.md` |

Only one file of his was touched: `obstacle_demo.py` and `detection_worker.py`
now import `YOLO` from `detector_backends` (it falls back to the CPU model when
there is no HAT, so behaviour on a laptop is unchanged).

**Start here on the rover: [first-step-after-merge.md](first-step-after-merge.md).**

## Not done yet (known gaps)

- **Nothing here has been run on the rover yet.** The scripts now respect the
  firmware's limits (`nav/paws_nav/rover_limits.py`: throttle capped at 0.20,
  forward motion needs a fresh sonar echo of at least 40 cm), and were checked
  only against a fake rover. `box_test.py`, `lawnmower_circuit.py`,
  `lawnmower_with_detection.py` and `obstacle_demo.py` default to 0.2, and stop
  with a clear message if the firmware keeps zeroing forward throttle.
  `lawnmower_with_detection.py --drive` also needs a working sonar to start and
  pauses on a missing or close sonar reading.
- **The timings were guessed at 0.3 throttle.** At 0.2 the strips are shorter
  and the quarter-turns rotate less. Re-tune `--strip-s` / `--turn-s`
  (and the constants in `box_test.py`).
- **One process owns the camera and the ESP32 port.** Stop
  `paws-rover.service` before running any of the scripts above.
- **Dashboard vs. script**: which one is the main way to run the rover is still
  being decided by the team.
- **`HardwareIO` (the dashboard's camera loop) still runs YOLO on the CPU**; it
  does not use `detector_backends` yet.
- `*.tflite` models are git-ignored (see the README); copy them onto the Pi.
- `esp32_firmware/PROTOCOL.md` still has stale text (BMI270, ESP32-S3 pins).
