# Avoid test: drive around obstacles and finish the route

Dashboard test **"Drive around obstacle and finish the route"**. Logic is in `nav/paws_nav/detour.py`;
the dashboard wiring is in `nav/scripts/dashboard_tests.py`; each run is logged by `nav/scripts/run_logger.py`.

## What it does

The rover drives a straight route (default **5 m**). When an object is in its path it swerves around it,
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

A fresh no-echo report allows forward travel. Starting a new swerve requires a measured
range. During an active detour the camera continues observing the obstacle.

## The phases

1. **Follow**: hold the original line (heading 0). Stop if the sonar reads 60 cm or less (too close to
   swerve; this also covers things the camera cannot recognise). Start a swerve when the sonar reads 150 cm
   or less **and** the camera sees an object in the path, for 2 cycles in a row.
2. **Swerve**: estimate the needed sideways offset from sonar range, the visible obstacle edge,
   and a nominal rover half-width plus clearance margin. Reduce the outward heading as the rover
   approaches that offset. Stop if the obstacle edge on the chosen side is clipped.
3. **Pass**: align with the original heading and stay offset while the obstacle is visible.
   After the tracked detection leaves the side of the image, require three fresh frames without
   it before starting a 50 cm estimated forward buffer. A reappearance resets the buffer.
   Stop if the end cannot be inferred within the pass limit. The front camera cannot guarantee
   side clearance, so validate this heuristic with supervised runs.
4. **Rejoin**: steer back to the line; when within 0.15 m and 10 degrees it is back to **Follow**.
5. At the end of the route: **Passed** if at least one detour happened and the rover is within 0.3 m of the
   line and 15 degrees of the original heading. A route with no obstacle ends "no obstacle was met".

Safety checks: stops if the gyro, camera or sonar data is missing; if the heading does not follow the
steering after 1 m of swerve (wrong gyro or steering sign); if the swerve has not cleared in 3 m; on a control
timing gap; and at the timeout (twice the route time plus 8 s).

## Settings

| Flag (`rover_dashboard.py`) | Default | Meaning |
|---|---|---|
| `--route-m` | 5 | Distance along the original line |
| `--avoid-trigger-cm` | 150 | Sonar range that starts a swerve |
| `--avoid-stop-cm` | 60 | Sonar range that stops instead of swerving |
| `--speed-mps` | 0.55 | Speed at 0.12 throttle (also used by the lawnmower's dead reckoning) |

Start-up prints the values in use. Bad values stop the dashboard with a message.

## Room size matters

One full detour (swerve, pass and rejoin) takes about **6.5 m** of route in the simulation. A 20 ft (6.1 m)
room is too short for the planned route in a straight line. Options:
- Run along the **diagonal** (about 8.5 m) with `--route-m 7`, the object about 2.5-3 m from the start.
- Keep the area ahead and 1 m either side of the line clear of chairs and tables, or the 50 cm backstop will stop the run.
- Keep a hand on STOP. The rover moves at about 0.55 m/s.

## What is logged

Every real-rover run (not the simulator) writes to `nav/test_runs/` in the folder the dashboard runs from
(git-ignored):

- `<date>_<time>_<test>.json`: settings, events (swerve start, clearance, rejoin, sonar lost/back), the outcome,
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
- Test objects of different widths and lengths. Use enough space to observe the rejoin and check the nominal rover width and margin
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
| | | | |

## Label-free detours

The optional free-space backend uses one geometry profile for the installed camera.
Park the rover level and measure four non-collinear floor markers once, recording each
marker's lateral and forward position in metres from the rover's centreline and front
sonar reference. Record the pixel column and row of each corresponding point in a
full-size camera image. Save the geometry as JSON and set `PAWS_GROUND_CALIBRATION`
to its path. Recalibrate if the camera mount moves or image framing changes.

The JSON fields are `image_size` as [width, height], four `ground_corners_m` pairs as
[right, forward], four corresponding `corners_px` pairs as [column, row], and grid bounds
`half_width_m`, `near_m`, and `far_m`. Bounds are 0.8�3 m half-width, 0.15�0.45 m near,
and 2�5 m far. Floor color is not part of this profile.

Install CPU `onnxruntime` in the Pi virtual environment when enabling this feature.
The default checkpoint is `nav/vision_models/segformer-b0-ade20k-int8.onnx`.
`PAWS_FREE_SPACE_MODEL` can override that path with a compatible ADE20K SegFormer
ONNX export. Setting `PAWS_GROUND_CALIBRATION` enables this input for real driving.
A separate worker reads the newest camera image, with no inference queue. Masks
older than 0.70 seconds cannot authorize a maneuver. If fresh masks disappear during
a detour that started with ground evidence, the controller stops. Existing run logs
include inference time and ground-frame age.

The controller projects the mask onto the ground grid. Low-confidence and off-screen
cells are unknown. Sonar plus a blocked patch can start an unclassified detour when
there is observed clear space beside it. The same evidence is used by the obstacle
diagnostic and autonomous search. Missing calibration, missing model, and unknown
side clearance cannot authorize an unclassified detour.

### Measured chassis planner for Start Search and Drive Around Obstacle

Set `PAWS_CHASSIS_PROFILE` or pass `--chassis-profile` to the dashboard with
the path to a JSON file containing these measurements in metres. Both modes
use it with `PAWS_GROUND_CALIBRATION` (ground origin below the front sonar).
Without a chassis profile both modes retain the previous detour controller.
With a chassis profile, missing ground evidence prevents a detour.

| JSON field | Measure on the loaded rover |
| --- | --- |
| `length_m` | Overall horizontal length including projecting equipment. |
| `rear_overhang_m` | Rear axle centerline to the rearmost point. |
| `sonar_ahead_of_rear_axle_m` | Rear axle centerline to the front sonar face, measured forward. |
| `left_radius_m` | Radius traced by the rear axle midpoint at 12% throttle and full left steering. |
| `right_radius_m` | Repeat with full right steering. |

Hold the manual Left or Right button on level ground. Once the circle is
steady, measure the diameters across the centers of both rear tire tracks.
The rear axle midpoint radius is (inner diameter + outer diameter) / 4.
Repeat for each direction. Width is already set to 0.325 m. The side margin
is 0.15 m. No firmware change is needed.

The local grid holds recent floor and obstacle observations. The controller
checks candidate curves against the rotated body footprint and reevaluates
the return to the original segment each control cycle. Motion is estimated
from speed and gyro heading. Unresolved sonar echoes reserve space around the
range using an assumed 15-degree beam half-angle. Unseen floor can prevent a
swerve, particularly from a parked start close to an obstacle. For the first
driving trial allow a straight approach to collect floor observations. Verify
steering response, actual corner clearance and control timing on the rover.

### SegFormer evaluation checkpoint

`nav/vision_models/segformer-b0-ade20k-int8.onnx` is a CPU evaluation candidate.
The [Xenova ONNX export](https://huggingface.co/Xenova/segformer-b0-finetuned-ade-512-512/blob/main/onnx/model_quantized.onnx)
is derived from [NVIDIA SegFormer-B0 ADE20K](https://huggingface.co/nvidia/segformer-b0-finetuned-ade-512-512),
whose model card links the license. The adjacent JSON lists the output classes.
The checkpoint drives the optional CPU adapter when the geometry profile is configured.
Verify the masks and benchmark CPU latency alongside pet detection on the parked rover
before running a supervised detour.

SHA-256: `9a98d6daf3d926869ab8cc4c2ed7374a2bc23b889bb7ca3b0915d15e3c4756bb`.
