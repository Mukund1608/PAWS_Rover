# PAWS nav: checkpoint (branch `testing-1`)

Last updated 2026-11-18. Short, current-state version. The long simulation-era
history (MDR/CDR, PyBullet, dashboard demo) is in `nav/CHECKPOINT.md` on the
`hardware-deployment` and `main` branches.

## Where we are

- **Hardware works.** The power problem (PCB soldering) is fixed and the rover
  drives. Steering was not turning on the first runs; the steering signal was moved
  from GPIO26 to **GPIO18** by the hardware team. That change is **not in this
  branch's firmware source or wiring docs yet** (they still say 26).
- **Software is simulation-validated.** The job now is to find out what works on the
  real rover, one behaviour at a time (a senior's suggestion), not all MDR features
  at once.
- **Detection** ran on the Hailo AI HAT at CDR (2026-11-02): first on-rover confirmation.
  FPS, the `.hef` and the `[detector]` line were not recorded.
- **Audio detection** (John) is working and tested by the team.
- **Hardware code follows Shashwat's repo** (firmware, pins, Pi link, sonar, dashboard
  on port 8082). This branch = his repo + our navigation work.

## Test plan: [ROVER_TESTS.md](ROVER_TESTS.md)

| Node | What | Status |
|---|---|---|
| 0 | preflight: link, sonar, steering, camera + detector speed | built; **not run on the rover** |
| 1 | straight line when triggered | built; **not run on the rover** |
| 2 | straight line, stop on a pet | built; **not run on the rover** |
| 3 | straight line, swerve around an obstacle | built; **not run on the rover** |

"Built" = unit-tested (`nav/tests/test_node_kit.py`) and run end to end against a fake
rover with the same sonar interlock as the firmware, a fake camera and a scripted
detector. Nothing about real speed, drift, camera distance or steering is known yet.

After nodes 1-3 pass: the lawnmower tests (`nav/scripts/later_tests/`), re-tuned for
throttle 0.2 (their timings were guessed at 0.3), then swerve-and-rejoin (not built).

## Facts about the rover

- Firmware limits: throttle +/-0.20; steering +/-30 deg (+ = right); forward needs a
  fresh sonar echo of at least 40 cm or the command is zeroed silently; no command for
  0.5 s stops it. No heading sensor (accelerometer only): straight lines are open loop.
- Size: camera lens 18-20 cm off the floor, 33 cm wide, 46 cm long, wheelbase 30.5 cm.
  Front sonar about 10 cm off the floor. Predicted turning radius about 0.5 m at 30 deg
  (his code assumes 0.82 m): unmeasured.
- One process owns the camera and the ESP32 port: stop `paws-rover.service` first.

## Open items

1. Run nodes 0-3 on the rover and send back `nav/test_runs/*.json`.
2. Numbers still needed for swerve-and-rejoin: **speed at 0.2** and **drift** (node 1 asks
   for them), **stopping distance** (node 2 records it from the sonar), the `c=` closeness
   at 1, 1.5, 2 and 3 m (read it off the live view), FPS, and the **turning circle** at full
   left and right (not covered by the nodes).
3. Push the `SERVO=18` change into the firmware source and wiring docs (hardware team's repo).
4. Decide dashboard vs script as the main way to run the rover (team decision, pending).
5. `HardwareIO` (the dashboard's camera loop) still uses CPU YOLO, not `detector_backends`.
6. `esp32_firmware/PROTOCOL.md` has stale text (BMI270, ESP32-S3 pins).
7. Unresolved from the hardware docs: motor movement while the pump runs; intermittent
   accelerometer readings.

## Not on this branch (kept local on purpose)

Detection confusion-matrix tooling and our first ultrasonic prototype (superseded by
his `SonarAvoider`). GPS is dropped (indoor demo); its scripts stay but are not used.
