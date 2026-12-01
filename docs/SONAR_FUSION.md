# Sonar + camera fusion

Branch `sonar-fusion`, built on John's `Complete-Version_Demo-Day` (`c55296f`).
Covers the dashboard **straight**, **avoid** and **pet** tests. Wiring and firmware are unchanged from that branch.

## Why

The rover stopped for anything the camera saw, however far away. The straight test would not even
start because the camera saw a chair about 25 m away. The camera knows what an object is and which way
it is, but not how far: its only distance hint is `closeness` (the bottom edge of the box divided by the
frame height), which is uncalibrated. The sonar knows the real distance, but only straight ahead (one narrow
beam, about 4 m range) and not what the object is. Before this change the sonar was only a brake
(40 cm in the firmware, 50 cm in the tests, 90 cm in the lawnmower) and was never used to judge the camera.

## The rule

**A camera object in the rover's path counts only when the sonar says it is near.**

"In the path" means inside the straight-ahead corridor (8 degrees each side plus 3 degrees margin).

| Situation | What happens |
|---|---|
| Camera sees an object in the path, sonar reads **far** (over 120 cm) | Object is **ignored**. Rover keeps driving. |
| Camera sees an object in the path, sonar reads **120 cm or nearer** | Object counts. Straight test stops. Avoid test starts swerving. |
| Avoid test, sonar reads **60 cm or nearer** | Too close to swerve around: the test **stops**. |
| Camera sees an object in the path, **no sonar echo** | Falls back to the camera hint: `closeness` under 0.62 is ignored (far), 0.62 or more still stops the run. |
| Object beside the path | Unchanged: handled by `ObstacleAvoider` as before. |
| Sonar sees something under **50 cm**, camera sees nothing | Still stops (existing backstop). Firmware still refuses forward motion under 40 cm. |
| Pet test, pet detected, sonar reads **100 cm or nearer** | **Stops**: "Passed: pet detected (85 cm)". |
| Pet test, pet detected but sonar reads **farther** | Keeps driving. A pet the camera says is very close (`closeness` 0.85+) still stops. |
| Pet test, pet detected, **no echo** | Stops only if the camera says the pet is close (0.62+). |

## Defaults and how to change them

| Flag on `rover_dashboard.py` | Default | Meaning |
|---|---|---|
| `--react-cm` | 120 | A camera object in the path counts once the sonar reads this near |
| `--stop-cm` | 60 | Avoid test stops instead of swerving at this range |
| `--pet-stop-cm` | 100 | Pet test stops on a pet this near |

Rules: `50 <= stop-cm < react-cm <= 400`, and `50 <= pet-stop-cm <= 400`. A bad value stops the dashboard
at start-up with a message. The values in use are printed when the dashboard starts:
`Sonar fusion: react 120 cm, pet stop 100 cm, stop 60 cm`.

These defaults are smaller than first planned (150 / 120 / 70) because the tests drive at 0.12 throttle, not 0.2.

## How to use it on the rover

```bash
cd /home/sdp/paws-rover/nav
python scripts/rover_dashboard.py --hardware                       # defaults
python scripts/rover_dashboard.py --hardware --react-cm 150 --stop-cm 70 --pet-stop-cm 120   # tuned
```

Open the dashboard (port 8082), pick a test, press Start test. The status line shows the sonar distance and, when
something was ignored, how many camera objects: `straight: 2.1 s, front 280 cm, 1 far camera object(s) ignored`.

What to check:
1. **Straight:** a chair far down the room should no longer block the start. A chair or person placed in the path
   should stop it at about 120 cm, with "(NNN cm)" in the message.
2. **Avoid:** a person in the path should make it steer around, starting at about 120 cm.
   If it ends with "too close ahead", the swerve started too late: raise `--react-cm` (try 150).
3. **Pet:** a pet far away is ignored; the rover stops when it is within about 100 cm.

If the dashboard runs as the `paws-rover` systemd service, add the flags to its `ExecStart` line in
`deploy/systemd/paws-rover.service` (or stop the service and run the command above by hand).

## What was implemented (log)

| File | Change |
|---|---|
| `nav/paws_nav/ultrasonic.py` | New: `FusionThresholds`, `THRESHOLDS`, `configure_thresholds`, `sonar_range_cm`, `range_closeness`, `fuse_obstacles`, `pet_close_enough`, `obstacle_in_path`. `clear_camera_with_no_echo` takes an optional `obstacles` list. `SonarAvoider` and `straight_path_obstructed` behave as before. |
| `nav/scripts/dashboard_tests.py` | Straight, avoid and pet tests use the fused obstacle list and `pet_close_enough`. The result text reports ignored objects. The 50 cm backstop is now the named constant `BACKSTOP_CM`. |
| `nav/scripts/rover_dashboard.py` | The no-echo send path uses the fused obstacles in test mode. New flags `--react-cm`, `--stop-cm`, `--pet-stop-cm`. |
| `nav/scripts/auto_io.py` | The camera data gains `pet_closeness` (nearest pet's closeness). The demo's "Camera obstacle" button now reads 100 cm by sonar so the demo still shows a near obstacle. |
| `nav/tests/test_sonar_fusion.py` | 22 new tests (building blocks and the dashboard tests). |
| `nav/tests/test_dashboard_runs.py` | The pet test now sets sonar to 80 cm, because a pet at 200 cm no longer stops the rover. |
| `docs/ROVER_TESTS.md` | Short section on the settings. |

How the avoid test uses the sonar: the camera obstacle's `closeness` is replaced by a value worked out from the sonar
range (just reacting at 120 cm, "too close" at 60 cm or nearer), so the existing, already-tested `ObstacleAvoider`
logic is reused unchanged.

## Not changed (known limits)

- **Lawnmower (`auto_search.py`) and box/circuit courses are unchanged.** In the lawnmower any swerve is treated as a failure,
  because the swerve throttle (0.12 x 0.6 = 0.072) is below the 0.12 drive speed, so it stops at the first obstacle. That needs a
  separate fix.
- **One sonar beam.** Objects off to the side are not ranged. During a swerve the sonar turns with the rover and its reading jumps.
- **Swerve room.** With a turning radius around 0.8 m, a swerve that starts inside about 1 m may not clear a person.
- **`closeness`** is still an uncalibrated proxy; it is only the fallback when there is no sonar echo.
- Not yet run on the rover. Unit tests were run with a small stand-in for `pytest` (141 passed). Four UART port tests
  in `test_hardware_integration.py` need pytest's `monkeypatch` and were not run; that code is untouched.
