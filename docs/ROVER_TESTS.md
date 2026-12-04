# Dashboard rover tests

Open Rover tests on the dashboard, select a test and press Start test. STOP ROVER ends any test. Loss of the browser heartbeat, ESP32 link, or required sensor clearance stops a run. The active test shares the dashboard camera and serial connection.

- Preflight checks the link, front sonar, camera, and steering feedback at zero throttle.
- Drive straight ramps to 15% throttle and ends after five seconds. Measure distance and drift on the floor.
- Pet stop drives for up to ten seconds and stops on dog or cat detection.
- Obstacle avoidance drives a route (10 m by default), swerves around obstacles on a sonar-plus-camera trigger, rejoins the line and finishes the route. See [AVOID_TEST.md](AVOID_TEST.md). Runs are logged to `nav/test_runs/`.
- Obstacle avoidance + pet drives the same detour and also stops the moment the camera sees a dog or cat (confidence 35% or more), at any point in the run, with the message `Passed: pet detected (...)`. The message names the animal, the detour phase (follow, swerve, pass or rejoin) and the estimated position. Both detections are exercised in one run. Logged as `*_avoid-pet.json`.

Use demo mode to exercise the dashboard before running the tests on the rover. Camera status identifies AI HAT+ or CPU fallback on hardware.

Box drive repeats a two-second straight and a 1.5-second left turn four times. The lawnmower circuit uses four three-second strips and alternating three-second U-turns. The detection variant pauses route timing while camera detections are present. All variants require front sonar clearance and fresh browser heartbeats. Completion means the timed sequence finished. Measure the actual path, drift and turning radius on hardware before interpreting the shape.
