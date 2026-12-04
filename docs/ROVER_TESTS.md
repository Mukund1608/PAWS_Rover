# Dashboard rover tests

Open Rover tests on the dashboard, select a test and press Start test. STOP ROVER ends any test. Loss of the browser heartbeat, ESP32 link, or required sensor clearance stops a run. The active test shares the dashboard camera and serial connection.

- Preflight checks the link, front sonar, camera, and steering feedback at zero throttle.
- Drive straight ramps to 15% throttle and ends after five seconds. Measure distance and drift on the floor.
- Pet stop drives for up to ten seconds and stops on dog or cat detection.
- Obstacle avoidance drives a route (10 m by default), swerves around obstacles on a sonar-plus-camera trigger, rejoins the line and finishes the route. See [AVOID_TEST.md](AVOID_TEST.md). Runs are logged to `nav/test_runs/`.
- Obstacle avoidance + pet drives the same detour and also watches for a dog or cat (confidence 50% or more). After the first sighting it keeps going until the pet is about 2 ft away (judged from where its feet sit in the picture), then stops with `Passed: pet detected (...)`; a sighting during the swerve or pass stops it at once. The message names the animal, why it stopped, the detour phase and the estimated position. Logged as `*_avoid-pet.json`. The plain pet test stops on its first 50% sighting.

Every logged run (real rover only) also saves its camera frames, for data collection, in `nav/test_runs/<run>_frames/`: one JPEG per frame (the exact image the detector ran on, named by `frame_id`) and `frames.jsonl` with each frame's time since the test started, the detector backend and every detection (kind, label, confidence, pixel box, bearing, closeness). The run log's samples carry the same `frame_id` plus the gyro rates, yaw, sonar and steering, so a frame can be matched to the readings around it. A frame is about 100-200 KB at 10 frames per second, so a 20 s run is roughly 20-40 MB. Recording stops by itself at 3000 frames or when less than 1 GB of disk is free, and frames are dropped (and counted in the log's `extra.frames`) rather than ever slowing the rover. Use `--frame-every 2` to keep every second frame, or `--frame-every 0` to turn it off.

Use demo mode to exercise the dashboard before running the tests on the rover. Camera status identifies AI HAT+ or CPU fallback on hardware.

Box drive repeats a two-second straight and a 1.5-second left turn four times. The lawnmower circuit uses four three-second strips and alternating three-second U-turns. The detection variant pauses route timing while camera detections are present. All variants require front sonar clearance and fresh browser heartbeats. Completion means the timed sequence finished. Measure the actual path, drift and turning radius on hardware before interpreting the shape.
