# Dashboard rover tests

Open Rover tests on the dashboard, select a test and press Start test. STOP ROVER ends any test. Loss of the browser heartbeat, ESP32 link, or required sensor clearance stops a run. The active test shares the dashboard camera and serial connection.

- Preflight checks the link, front sonar, camera, and steering feedback at zero throttle.
- Drive straight ramps to 15% throttle and ends after five seconds. Measure distance and drift on the floor.
- Pet stop drives for up to ten seconds and stops on dog or cat detection.
- Obstacle avoidance runs for up to ten seconds and reports when the path clears after steering around an obstacle.

Use demo mode to exercise the dashboard before running the tests on the rover. Camera status identifies AI HAT+ or CPU fallback on hardware.

Box drive repeats a two-second straight and a 1.5-second left turn four times. The lawnmower circuit uses four three-second strips and alternating three-second U-turns. The detection variant pauses route timing while camera detections are present. All variants require front sonar clearance and fresh browser heartbeats. Completion means the timed sequence finished. Measure the actual path, drift and turning radius on hardware before interpreting the shape.
