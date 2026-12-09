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
3. **Pass**: straighten up (heading 0) and drive on until 0.3 m of margin beyond the object (object assumed
   0.6 m deep). It cannot hand over to the rejoin until it is within 20 degrees of straight.
4. **Rejoin**: aim back toward the line in proportion to the offset (60 degrees per metre, never steeper than
   25 degrees), aiming at where the rover will be 0.3 m ahead because the real rover turns about 0.3 s after the
   command. When within 0.1 m of the line **and** within 4 degrees of the original heading it is back to **Follow**.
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
| `not rejoining the line` | In the rejoin phase, after 2.0 m of driving it must be at least 0.2 m closer to the line | `rejoin_check_m`, `rejoin_gain_m` |
| `drifted ... m sideways` | Estimated offset from the line is more than 1.5 m (normal detours peak near 0.9 m) | `max_offset_m` |
| `sonar blind ... while angled` | In the pass phase, no sonar echo for 2.0 s while more than 20 deg off the line (a wall seen at an angle bounces the pulse away, so "no echo" is not "clear") | `blind_s`, `blind_yaw_deg` |
| `gyro frozen` | All three gyro rates read exactly 0 for 0.8 s while driving. A working gyro always shows some noise (in 40 logged runs the longest run of exact zeros was 0.1 s); in the Dec 4 run `052725` the gyro read 0 for the whole run, the heading never changed and the steering sat at full lock for 2 s | `frozen_gyro_s` |

In the simulator (which includes the real 0.3 s steering delay), a rover that cannot steer back stops about
1 m past the chair at 1.1-1.4 m sideways: by the sideways limit in the hallway settings (1.1 m), by
"heading not returning" with the default limit (1.5 m).
Cost: a detour that genuinely needs more room, or a return turn that is much weaker than expected (the sim
stops at about half strength), will stop early. The message says which rule fired, so that limit can be loosened
in `DetourSettings` (nav/paws_nav/detour.py). No echo while heading straight is normal (nothing within 4 m), so it is not a stop.

## Settings

| Flag (`rover_dashboard.py`) | Default | Meaning |
|---|---|---|
| `--route-m` | 7 | Distance along the original line (demo hallway; 10 m was the earlier default) |
| `--avoid-trigger-cm` | 150 | Sonar range that starts a swerve |
| `--avoid-stop-cm` | 60 | Sonar range that stops instead of swerving |
| `--avoid-side` | auto | `auto` = camera picks the side; `left` / `right` forces it |
| `--avoid-clearance-m` | 0.5 | Sideways distance of the swerve (0.5 for the hallway, 0.6 in open space) |
| `--avoid-max-offset-m` | 1.1 | Stop if this far sideways of the line (1.1 for the hallway, 1.5 in open space) |
| `--speed-mps` | 0.55 | Speed at 0.12 throttle (also used by the lawnmower's dead reckoning) |

Start-up prints the values in use. Bad values stop the dashboard with a message.

## Demo day settings (Dec 9)

The Pi's dashboard runs with `--avoid-clearance-m 0.5 --avoid-max-offset-m 1.1 --route-m 7`. These are now also the defaults
of `rover_dashboard.py`, so the repo and the Pi agree (the Pi's systemd drop-in `zz-zz-hallway.conf` still passes them
explicitly). The swerve side is automatic.

- **Side:** with the right side blocked by things the camera labels (people, chairs, a table) the swerve goes left. On Dec 8
  the left detour completed in 7 of 8 runs, peaking 0.82-0.87 m sideways (limit 1.1 m). The one stop was something stepping
  into the sonar beam at 49 cm.
- **Camera-blind blockers:** a plain box on the right is not seen by the camera, so the rover swerves toward it and stops
  at the sonar backstop (26 cm in the Dec 8 run). Use objects the camera labels.
- **Route 7 m:** the run ends when the route is finished, so put the pet where the rover's 2 ft stop point is within about
  6.5 m along the line, or it ends with "7 m route finished" before the pet is reached.
- **Left-swerve room:** the sonar read 51-74 cm during left detours in the hallway (backstop 50 cm). Keep the left side clear.

## Room size matters

One full detour (swerve, pass and rejoin) takes about **6.5 m** of route in the simulation. A 20 ft (6.1 m)
room is too short for a 10 m route in a straight line. Options:
- Run along the **diagonal** (about 8.5 m) with `--route-m 7`, the object about 2.5-3 m from the start.
- Keep the area ahead and 1 m either side of the line clear of chairs and tables, or the 50 cm backstop will stop the run.
- Keep a hand on STOP. The rover moves at about 0.55 m/s.

## The shape of the detour (changed Dec 2, after the first hallway runs)

Real runs showed the rover stayed in the far lane a bit long, merged back at a steep angle (about 35 degrees, still
pointing 8-9 degrees off when it declared "back on the line") and finished the route left of the starting line.
The simulator now includes the real 0.3 s steering delay and reproduces those runs (swerve peak +41 deg, rejoin
peak -37 deg, hand-over -9 deg, end offset -0.09 m; real: +41, -33 to -36, -7.5 to -9.4, -0.09 to -0.15 estimated).
Same simulator, 0.5 m swerve (hallway settings), old shape against new:

| | Old | New |
|---|---|---|
| Time spent straight in the far lane (pass) | 1.47 m | 1.20 m (most of it is still turning back from 42 deg) |
| Steepest rejoin angle | -41 deg | -25 deg |
| Length of the merge | 2.1 m | 3.2 m |
| Heading when "back on the line" | -9 deg | -4 deg |
| Furthest across the line | -0.11 m | 0.00 m |
| Gap to a 0.6 m chair, peak sideways offset | 0.29 m, 0.95 m | 0.29 m, 0.95 m |

It holds up in the simulator across steering delays of 0.15-0.45 s, wheel angles of 20-26 deg, speeds 0.45-0.62 m/s
and chairs 0.5-0.8 m wide: always passes, never crosses the line by more than 0.07 m, ends within 0.07 m of it.
A rover that turns 30% less than assumed (14 deg wheel angle) is stopped by the safety checks, not left to wander.
**This only fixes the shape the course asks for. The real rover finished 0.6-0.9 m left of where the log said it was,
so the position estimate itself is still unverified: compare the gyro columns with `nav/scripts/compare_runs.py`.**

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

Temporary service override on the Pi (it survives an SSH drop, and removing the file undoes it). systemd applies
override files in alphabetical order and the last `ExecStart` wins. The Pi already has `zz-rover-speed.conf`, so this
file is named `zz-zz-hallway.conf` to sort after it (check with `systemctl cat paws-rover.service`):

```bash
ssh -t sdp@169.254.174.68 'sudo mkdir -p /etc/systemd/system/paws-rover.service.d && printf "[Service]\nExecStart=\nExecStart=/home/sdp/paws-venv/bin/python /home/sdp/paws-rover/nav/scripts/rover_dashboard.py --hardware --obstacle-avoidance --manual-without-sonar --speed-mps 0.54 --host 0.0.0.0 --port 8082 --avoid-side right --avoid-clearance-m 0.5 --avoid-max-offset-m 1.1\n" | sudo tee /etc/systemd/system/paws-rover.service.d/zz-zz-hallway.conf >/dev/null && sudo systemctl daemon-reload && sudo systemctl restart paws-rover.service'
```

Back to the normal settings:

```bash
ssh -t sdp@169.254.174.68 'sudo rm /etc/systemd/system/paws-rover.service.d/zz-zz-hallway.conf && sudo systemctl daemon-reload && sudo systemctl restart paws-rover.service'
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

## Obstacle avoidance + pet detection (test `avoid-pet`)

Pick "Drive around obstacles, stop if a pet is seen" on the dashboard. It runs exactly the detour above, plus a pet rule:

1. **Sighting:** the camera reports a dog or cat at **50% or more**. (The camera's own floor is 35%; weaker detections are still logged with their frames but do not count.)
2. **Approach:** the rover keeps following the detour logic and stops when the first of these happens:
   - the bottom edge of the pet's box reaches 78% of the picture height, about **2 ft** from the pet after braking;
   - the pet has not been detected (at 35% or more) for 0.8 s;
   - it has driven 1.0 m (estimated) since the first sighting.
3. **Swerve or pass:** a sighting while swerving or passing (the phases that run along a wall) stops it at once.

The result reads like `Passed: pet detected (dog 67%), stopped because it is close (feet at 79% of the picture height, about 2 ft); rejoin, 5.7 m along the route, +0.15 m sideways`. The log (`*_avoid-pet.json`) records every pet's confidence and box position per sample (`pets`), a `pet sighted` event and the final stop, so a false stop (a chair read as a dog) can be told apart from a real one.

**Where 78% comes from.** The sonar cannot measure the pet (its single beam does not point at a pet off to one side, and in the Dec 4 runs it read 170-200 cm of something else), so the distance comes from where the pet's feet sit in the picture. On a flat floor that gives distance about 0.19 m / (closeness - 0.54), with 0.54 being the horizon height in the picture. That constant was calibrated from two frames (the pet at closeness 0.68-0.70 when the rover stopped about 3.5 ft away; the rover coasts about 0.2 m after the stop decision). Treat it as a first estimate: measure the real distance after each run and adjust `PET_STOP_CLOSENESS` in `dashboard_tests.py`. The laptop-screen test pet has its feet above the laptop base, so the rover will stop slightly closer to the laptop than to a real pet with the same box.

What to look for: a run with only chairs should behave like `avoid` (swerve, rejoin, finish, no pet message); a run with a pet should stop about 2 ft away with the pet message.

## The DEMO test (`demo`)

The main test for demo day, first in the dashboard dropdown ("DEMO: straight line test"); the older tests sit under "Other tests". It is exactly `avoid-pet` (below) under its own name: it drives the straight route, swerves around obstacles with the sonar-led swerve, rejoins the line, and stops with `Passed: pet detected (...)` about 2 ft from a dog or cat (50% confidence or more). Logs are saved as `*_demo.json` (and `*_demo_frames/`). `avoid` (no pet rule) and `avoid-pet` still exist and behave identically.

## Lawnmower circuit with detection (`lawnmower`, secondary test)

A search pattern for open floor, kept for when there is space; it is not meant for the 8 ft hallway. It drives **4 strips of 6 m** (`--lawn-strips`, `--lawn-strip-m` on the dashboard) joined by U-turns, and every strip is the same detour course as `demo`: the sonar-led swerve around obstacles, the rejoin, all the fail-safes, and the same pet rule (50% sighting, stop about 2 ft away; a pet seen during a swerve, pass or U-turn stops it at once). It ends with `Passed: pet detected (...)`, or with `Ended: 4 strip(s) of 6 m finished with N detour(s), no pet found`. It replaces the old timed lawnmower test, which used 1.6 m strips, no gyro and no swerving.

- **U-turns** are closed on the gyro heading, not timed: full steering lock (30 degrees) until the heading has turned 170 degrees (about 1.6 m of driving), then the next strip starts along the new heading. They alternate left, right, left, so the strips march sideways, about 1 m apart.
- **A strip that reaches its end in the middle of a detour** keeps going (up to 4 m, `overrun_m`) until it is back on its line, and only then turns. A detour takes about 7 m, so a 6 m strip with an obstacle in it is 7 m long. If it still is not back on the line, the test stops with the usual "not rejoining" or "before rejoining" message instead of turning from a bad position.
- **U-turn fail-safes:** stop if the heading does not follow the steering (10 degrees after 0.5 m), if the turn is not done within 4 m or the time limit, if the sonar reads 50 cm or less, or if the gyro or camera is missing or the gyro frozen.
- **The sideways limits come from the same dashboard flags as `demo`.** The Pi's hallway flags (swerve always right, 0.5 m out, 1.1 m sideways limit) apply to every strip; for an open floor use the defaults (clearance 0.6 m, limit 1.5 m, side automatic) if you want it to choose the swerve side.
- Logged as `*_lawnmower.json` (the samples carry `strip` and `strips`; events are prefixed `strip 2/4:`).
- Not yet driven on the rover: only simulated and unit-tested. Try a short one first (`--lawn-strips 2 --lawn-strip-m 4`), with the pet well off to one side.

## Sonar-led swerve (standard in `avoid` and `avoid-pet`)

Why: the camera model has no "recycling bin" class, so in the Dec 5 runs the swerve only started when it happened to call the bin a "dining table". The sonar reliably sees the bin, so **the sonar alone starts the swerve**. It was first tried as separate `avoid-sonar` tests; after the hallway runs (Dec 7) it replaced the camera-confirmed trigger in both tests.

In the follow phase, if the sonar reads 150 cm or less for **3 cycles in a row** (about 0.3 s) the swerve starts even though the camera sees nothing in the path. If the camera does see the object it still starts the swerve as before (the sonar rule can only start it earlier, never later) and still picks the side; with nothing seen it swerves right (the hallway setting forces right anyway). A reading counts only when all of these hold, to keep walls and noise from triggering it:

- the rover is within 10 degrees of the route heading and within 25 cm of the line (a sonar pointing at a side wall is not an object);
- the reading is not an end wall: it is inside the remaining route length plus 30 cm;
- it did not jump up by more than 25 cm since the last cycle (a spurious short echo);
- no pet is in view (`avoid-pet`): the sonar would read the pet itself, and the pet rule decides instead.

All the existing fail-safes (heading not returning, not rejoining, drifted sideways, sonar blind, gyro frozen, 50 cm backstop) apply unchanged. The swerve event reads `by sonar alone, the camera sees nothing in the path` when the camera did not take part.

**Switch back.** Add `--no-sonar-swerve` to the dashboard's start-up flags to get the old camera-confirmed trigger (the start-up line then says `camera-confirmed swerve`), or roll the Pi back to release `avoid-d723e27`.

**Known limits.** Soft or angled objects can give no echo, and the single narrow beam can miss an object that is off to one side. A wall corner or pillar can read as an object, so check an empty-hall run after changing the route or the hallway. In the 8 ft hall start about 20 cm left of centre so the right swerve does not pin the rover against the wall.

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
