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

## Not done yet (known gaps)

- **The added scripts are not adapted to the rover's safety limits yet.**
  Throttle is capped at 0.20 on both the Pi and the ESP32 (the lawnmower scripts
  ask for 0.25 to 0.3 and get clamped), and forward motion needs a fresh sonar
  reading of at least 40 cm. `lawnmower_with_detection.py` has not been run
  against this firmware.
- **One process owns the camera and the ESP32 port.** Stop
  `paws-rover.service` before running any of the scripts above.
- **Dashboard vs. script**: which one is the main way to run the rover is still
  being decided by the team.
- **`HardwareIO` (the dashboard's camera loop) still runs YOLO on the CPU**; it
  does not use `detector_backends` yet.
- `*.tflite` models are git-ignored (see the README); copy them onto the Pi.
- `esp32_firmware/PROTOCOL.md` still has stale text (BMI270, ESP32-S3 pins).
