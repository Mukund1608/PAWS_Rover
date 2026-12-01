# Dashboard rover tests

Open Rover tests on the dashboard, select a test and press Start test. STOP ROVER ends any test. Loss of the browser heartbeat, ESP32 link, or required sensor clearance stops a run. The active test shares the dashboard camera and serial connection.

- Preflight checks the link, front sonar, camera, and steering feedback at zero throttle.
- Drive straight ramps to 15% throttle and ends after five seconds. Measure distance and drift on the floor.
- Pet stop drives for up to ten seconds and stops on dog or cat detection.
- Obstacle avoidance runs for up to ten seconds and reports when the path clears after steering around an obstacle.

Use demo mode to exercise the dashboard before running the tests on the rover. Camera status identifies AI HAT+ or CPU fallback on hardware.

Box drive repeats a two-second straight and a 1.5-second left turn four times. The lawnmower circuit uses four three-second strips and alternating three-second U-turns. The detection variant pauses route timing while camera detections are present. All variants require front sonar clearance and fresh browser heartbeats. Completion means the timed sequence finished. Measure the actual path, drift and turning radius on hardware before interpreting the shape.

## Sonar and camera together (straight, avoid and pet tests)

The camera says what and which way; the front sonar says how far (straight ahead only, one narrow beam, up to about 4 m). A camera object in the rover's path counts only when the sonar reads it near, so a chair across the room no longer stops a run.

| Setting | Default | Meaning |
|---|---|---|
| `--react-cm` | 120 | Straight/avoid: a camera object in the path counts once the sonar reads it this near. Straight stops; avoid starts to swerve. |
| `--stop-cm` | 60 | Avoid: an object this near is too close to swerve around, so the test stops. |
| `--pet-stop-cm` | 100 | Pet test: stops on a detected dog or cat this near. |
| (unchanged) | 50 | The tests still stop on anything the sonar reads under 50 cm, camera or not. Firmware refuses forward motion under 40 cm. |

- Far objects: a camera object in the path with the sonar far, or with no echo and a low camera `closeness` (under 0.62), is ignored. The result text says how many were ignored.
- No echo and the camera says the object is close (`closeness` 0.62 or more) still stops the run, as before.
- The pet test with no echo stops only if the camera says the pet is close.
- Box and lawnmower circuits and the automatic search are unchanged by this.
- Tune on the rover without editing code: `python scripts/rover_dashboard.py --hardware --react-cm 150 --stop-cm 70 --pet-stop-cm 120`. The values are printed at start-up.
- A swerve needs room: with about a 0.8 m turning radius, starting inside about 1 m may not clear a person. If avoid keeps ending with "too close ahead", raise `--react-cm`.
