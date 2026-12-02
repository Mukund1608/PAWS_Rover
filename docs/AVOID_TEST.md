# Avoid test: drive around obstacles and finish the route

Dashboard test **"Drive around obstacle and finish the route"**. Logic is in `nav/paws_nav/detour.py`;
the dashboard wiring is in `nav/scripts/dashboard_tests.py`; each run is logged by `nav/scripts/run_logger.py`.

## What it does

The rover drives a straight route (default **10 m**). When an object is in its path it swerves around it,
passes it, steers back to the original line and **keeps driving until the end of the route**. It no longer
stops when the obstacle is cleared.

## Why it was rewritten (Dec 2)

- Last night's version swerved but ended the test as soon as the path was clear.
- John's 5 m version added a rejoin, but a sonar rule that stops every test at 120 cm fired before the camera
  could start the swerve, so the rover just approached the obstacle and stopped.
- Its distance estimate assumed 0.3 m/s. The straight test measured **100-120 in in 5 s, about 0.55 m/s at 0.12
  throttle**, so the default speed is now 0.55 m/s (`--speed-mps`).

## Who decides what

| Sensor | Used for | Never used for |
|---|---|---|
| **Sonar** (front, one narrow beam, up to 4 m) | WHEN to swerve (150 cm) and when to stop (60 cm) | knowing what the object is, or anything beside the rover |
| **Camera** | confirming there is an object in the path, and choosing the side to swerve to | **distance** (its `closeness` guess was wrong for a chair 6 m away) |
| **Gyro + estimated speed** | where the rover is on the route (x across, y along) | |

**If the sonar loses its echo, the camera is not used to fill the gap.** The course logs "sonar has no echo",
ignores camera objects, and carries on from the gyro heading and estimated distance. A swerve already in
progress is not affected. A new swerve can only start with a sonar reading.

## The phases

1. **Follow**: hold the original line (heading 0). Stop if the sonar reads 60 cm or less (too close to
   swerve; this also covers things the camera cannot recognise). Start a swerve when the sonar reads 150 cm
   or less **and** the camera sees an object in the path, for 2 cycles in a row.
2. **Swerve**: turn away (to the side with nothing else in view; otherwise away from the object's centre) to
   a 45 degree heading until it is 0.6 m off the line. Only the 50 cm sonar backstop acts here, because the
   object is beside the rover and the beam can graze it.
3. **Pass**: straight (heading 0) until 0.6 m of margin beyond the object (object assumed 0.6 m deep).
4. **Rejoin**: steer back to the line; when within 0.15 m and 10 degrees it is back to **Follow**.
5. At the end of the route: **Passed** if at least one detour happened and the rover is within 0.3 m of the
   line and 15 degrees of the original heading. A route with no obstacle ends "no obstacle was met".

Safety checks: stops if the gyro, camera or sonar data is missing; if the heading does not follow the
steering after 1 m of swerve (wrong gyro or steering sign); if the swerve has not cleared in 3 m; on a control
timing gap; and at the timeout (twice the route time plus 8 s).

### "Not coming back" stops (added after the Dec 2 rover run)

On the real rover a run swerved out, then stayed on the diagonal (3.7 m sideways) and had to be stopped by hand.
These checks stop the rover early with a message saying which one fired:

| Stop message | Rule | Settings |
|---|---|---|
| `heading not returning` | In the pass phase, after 1.0 m of driving the rover must be within 20 deg of the original heading | `return_check_m`, `return_yaw_deg` |
| `not rejoining the line` | In the rejoin phase, after 1.5 m of driving it must be at least 0.2 m closer to the line | `rejoin_check_m`, `rejoin_gain_m` |
| `drifted ... m sideways` | Estimated offset from the line is more than 1.5 m (normal detours peak near 0.9 m) | `max_offset_m` |
| `sonar blind ... while angled` | In the pass phase, no sonar echo for 1.0 s while more than 20 deg off the line (a wall seen at an angle bounces the pulse away, so "no echo" is not "clear") | `blind_s`, `blind_yaw_deg` |

In the simulator, a rover that cannot steer back stops about 1 m past the chair, 1.0-1.3 m sideways.
Cost: a detour that genuinely needs more room, or a return turn that is much weaker than expected (the sim
stops at about half strength), will stop early. The message says which rule fired, so that limit can be loosened
in `DetourSettings` (nav/paws_nav/detour.py). No echo while heading straight is normal (nothing within 4 m), so it is not a stop.

## Settings

| Flag (`rover_dashboard.py`) | Default | Meaning |
|---|---|---|
| `--route-m` | 10 | Distance along the original line |
| `--avoid-trigger-cm` | 150 | Sonar range that starts a swerve |
| `--avoid-stop-cm` | 60 | Sonar range that stops instead of swerving |
| `--avoid-side` | auto | `auto` = camera picks the side; `left` / `right` forces it |
| `--avoid-clearance-m` | 0.6 | Sideways distance of the swerve (0.5 for the hallway) |
| `--avoid-max-offset-m` | 1.5 | Stop if this far sideways of the line (1.1 for the hallway) |
| `--speed-mps` | 0.55 | Speed at 0.12 throttle (also used by the lawnmower's dead reckoning) |

Start-up prints the values in use. Bad values stop the dashboard with a message.

## Room size matters

One full detour (swerve, pass and rejoin) takes about **6.5 m** of route in the simulation. A 20 ft (6.1 m)
room is too short for a 10 m route in a straight line. Options:
- Run along the **diagonal** (about 8.5 m) with `--route-m 7`, the object about 2.5-3 m from the start.
- Keep the area ahead and 1 m either side of the line clear of chairs and tables, or the 50 cm backstop will stop the run.
- Keep a hand on STOP. The rover moves at about 0.55 m/s.

## Narrow hallway (8 ft / 2.4 m wide)

With the default settings, a rover started in the middle of an 8 ft hallway touches the wall on its way round
the chair (simulated: the gap to the wall goes to about 0). The hallway recipe:

1. Start the rover about **0.8 m (31 in) from the left wall**, pointing down the hallway.
2. Put the chair on the line, 2.5-3 m ahead. It is forced to swerve **right**, toward the open side.
3. Run the dashboard with `--avoid-side right --avoid-clearance-m 0.5 --avoid-max-offset-m 1.1`.

Simulated gap to each wall stays above 0.4 m (weak 14 deg wheel angle to strong 26 deg), and the rover clears a
chair up to 0.8 m wide. The 1.1 m sideways limit stops a rover that is not coming back before the right wall.
The left side is not protected by the limit, so keep the first 2 m of the hallway on the left clear.
Cost: a 0.5 m swerve leaves less margin around the chair (about 0.2 m for a 0.6 m chair), so a wider chair may be brushed.

Temporary service override on the Pi (it survives an SSH drop, and removing the file undoes it):

```bash
ssh -t sdp@169.254.174.68 'sudo mkdir -p /etc/systemd/system/paws-rover.service.d && printf "[Service]\nExecStart=\nExecStart=/home/sdp/paws-venv/bin/python /home/sdp/paws-rover/nav/scripts/rover_dashboard.py --hardware --obstacle-avoidance --manual-without-sonar --speed-mps 0.54 --host 0.0.0.0 --port 8082 --avoid-side right --avoid-clearance-m 0.5 --avoid-max-offset-m 1.1\n" | sudo tee /etc/systemd/system/paws-rover.service.d/hallway.conf >/dev/null && sudo systemctl daemon-reload && sudo systemctl restart paws-rover.service'
```

Back to the normal settings:

```bash
ssh -t sdp@169.254.174.68 'sudo rm /etc/systemd/system/paws-rover.service.d/hallway.conf && sudo systemctl daemon-reload && sudo systemctl restart paws-rover.service'
```

## What is logged

Every real-rover run (not the simulator) writes to `nav/test_runs/` in the folder the dashboard runs from
(git-ignored):

- `<date>_<time>_<test>.json`: saved every 2 s while the test runs (result "in progress" if the rover lost
  power or crashed mid-run) and finalised when it ends. Contains settings, events (swerve start, clearance, rejoin, sonar lost/back), the outcome,
  and a sample every 0.1 s: sonar state and cm, motor feedback, yaw, the command sent, every camera object
  (label, left/right bearing, closeness), and for the avoid test the phase, estimated x/y/yaw, side and detour count.
- `SUMMARY.md`: one row per run (result, seconds, route y, detours, max offset, minimum sonar).

Copy them off the Pi to look at them, for example from the Mac:

```bash
scp -r sdp@169.254.174.68:/home/sdp/paws-rover/nav/test_runs ~/Desktop/rover_logs
```

## Assumptions to check on the rover

- Speed 0.55 m/s at 0.12 throttle (from one straight test; the estimate of position depends on it).
- Wheel angle at full steering is about 20 degrees (turning radius about 0.8 m).
- Gyro yaw increases when the rover turns right (the course checks this and stops if not).
- Object about 0.6 m wide and 0.6 m deep. A wider or deeper object may need `clearance_m` / `obstacle_depth_m`
  raised in `DetourSettings`.
- One sonar beam: an object off to the side, or one that gives no echo (soft or angled), is not seen.

## Tests

`nav/tests/test_detour.py`: 21 tests, driven by a small kinematic simulation of the rover (0.3 m wheelbase,
0.55 m/s, a 0.6 m chair). They cover swerving left and right, two chairs, a wider chair, sonar dropping out
mid-detour, no echo, objects only the sonar sees, a flipped yaw sign, an empty room and bad settings.
`nav/tests/test_dashboard_runs.py` has the dashboard-level and logging tests.

## Results

Fill in from `SUMMARY.md` after each session.

| Date | Setup | Result | Notes |
|---|---|---|---|
| Dec 2, run 1 | Pi over Wi-Fi, 10 m route, 150/60 cm | Stopped at 53 cm, no swerve | Sonar saw something dead ahead closing from 144 cm; the camera only saw a person at 24-33 deg (outside the path), so no swerve started. Stopped at 60 cm by design. |
| Dec 2, run 2 | same | Swerved right, stopped at 32 cm in the pass phase | Swerve worked: yaw 0 to 44 deg in about 2 s (about 40 deg/s, matches the 0.8 m turning radius). Max offset 0.83 m. Something about 32 cm away on the right ended it. |
| Dec 2, run 3 | same | Operator stopped at 13.9 s | Stayed on the diagonal: offset 3.74 m, route y 5.36 m, min sonar 89 cm, nothing stopped it. Log file saved empty (power lost?), so the cause is unconfirmed. Led to the "not coming back" stops above. |
