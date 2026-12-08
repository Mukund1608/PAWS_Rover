# Dashboard rover tests

Open Rover tests on the dashboard, select a test and press Start test. STOP ROVER ends any test. Loss of the browser heartbeat, ESP32 link, or required sensor clearance stops a run. The active test shares the dashboard camera and serial connection.

- Preflight checks the link, front sonar, camera, and steering feedback at zero throttle.
- Drive straight ramps to 12% throttle and ends after five seconds. Measure distance and drift on the floor.
- Pet stop drives for up to ten seconds and stops on dog or cat detection.
- Obstacle avoidance drives a route (5 m by default), swerves around obstacles on a sonar-plus-camera trigger, rejoins the line and finishes the route. See [AVOID_TEST.md](AVOID_TEST.md). Runs are logged to `nav/test_runs/`.

Use demo mode to exercise the dashboard before running the tests on the rover. Camera status identifies AI HAT+ or CPU fallback on hardware.

## Full search demo

Select **Full search demo with water** and press **Start Search**. The demo follows a
7 m straight route from the starting heading using the normal search and detour
controller. Set the bin on the route and arrange for the dog to be visible after
the rover rejoins. Provide room on both sides for the detour and put a tray at the
dispenser. The dashboard saves the dog photo and shows the rover's estimated
position when it saw the dog. The demo dispenses one short pulse after neutral
drive and pump-off feedback. Stop or loss of the ESP32 link or browser heartbeat
cancels dispensing. Check the pump with the rover stationary before the full run.
