# PAWS Nav Stack — Progress Checkpoint

Last updated: 2026-08-11

## Where we are in the build order

Build order (from project brief):
1. ~~Lawnmower/boustrophedon search pattern generator~~ — **done**
2. ~~Haversine bearing calculation~~ — **done**
3. ~~Proportional controller (heading error → motor differential)~~ — **done**
4. ~~Enum-based FSM (INITIALIZING → SEARCHING → APPROACHING → COMFORTING → DELIVERING → REPORTING → RETURNING)~~ — **done**
5. ~~Visual servoing for final approach~~ — **done**
6. VFH obstacle avoidance — **stretch goal, next/last item**

Nothing has been wrapped in a ROS1 node yet — everything so far is pure Python/NumPy core logic + pytest + matplotlib validation, per the agreed workflow. ROS glue is deliberately deferred until you confirm each core module. **Update:** ROS1 integration has since been confirmed as required before the Mid-Year Design Review, not just an eventual step — see the gap-assessment table under "Mid-Year Design Review (MDR) target" below.

## Repo layout

```
nav/
  paws_nav/
    __init__.py
    gps_utils.py            # latlon_to_enu / enu_to_latlon
    lawnmower.py             # generate_lawnmower_path
    bearing.py                # haversine_distance / bearing_deg
    heading_controller.py     # wrap_to_180 / compute_motor_commands
    mission_fsm.py             # MissionState / MissionEvent / MissionFSM / Target
    visual_servo.py            # Detection / compute_target_bearing / is_target_reached
    path_planning.py           # CircleObstacle / BoxObstacle / plan_path (A*)  [uncommitted]
  tests/
    test_gps_utils.py
    test_lawnmower.py
    test_bearing.py
    test_heading_controller.py
    test_mission_fsm.py
    test_visual_servo.py
    test_path_planning.py      # [uncommitted]
  scripts/
    visualize_lawnmower.py            -> scripts/lawnmower_preview.png
    visualize_bearing.py              -> scripts/bearing_preview.png
    visualize_heading_controller.py   -> scripts/heading_controller_preview.png
    visualize_visual_servo.py         -> scripts/visual_servo_preview.png
    simulate_mission.py                     -> scripts/mission_demo.gif                    [uncommitted]
    simulate_pybullet_obstacle_course.py     -> scripts/pybullet_obstacle_course.gif        [uncommitted]
    simulate_pet_rescue.py                  -> scripts/pet_rescue_demo.gif                 [uncommitted]
  13463_Australian_Cattle_Dog_v3.obj    # dog model (5.4MB), + .mtl + 2 texture jpgs below  [uncommitted]
  13463_Australian_Cattle_Dog_v3.mtl    # material, references the two textures            [uncommitted]
  Australian_Cattle_Dog_dif.jpg         # diffuse texture                                  [uncommitted]
  Australian_Cattle_Dog_bump.jpg        # bump map (unused by pybullet's GEOM_MESH loader)  [uncommitted]
  dragon-studio-free-dog-bark-419014.mp3  # bark sound, played via macOS `afplay`           [uncommitted]
  conftest.py       # adds repo root to sys.path so `paws_nav` imports work without installing
  requirements.txt  # numpy, pytest, matplotlib
  .venv/            # local virtualenv (numpy, pytest, matplotlib installed) -- pybullet is NOT here, see "demo track" below
```

Git repo lives at the PAWS_RoverCode root (one level up from `nav/`), pushed to
https://github.com/Mukund1608/PAWS_Rover — `main` tracks `origin/main`.
Note: the `nav/.venv` symlinks point at a Homebrew `python@3.14` install: if
`.venv/bin/python` ever comes up broken (e.g. after a `brew` upgrade/cleanup),
`brew install python@3.14` restores it without needing to recreate the venv.

## What each module does

### `gps_utils.py`
- `latlon_to_enu(lat, lon, origin_lat, origin_lon) -> (east_m, north_m)`
- `enu_to_latlon(east, north, origin_lat, origin_lon) -> (lat, lon)`
- Equirectangular approximation, WGS84 equatorial radius (`EARTH_RADIUS_M = 6378137.0`), scalar or array-broadcastable.
- This is the conversion layer everything else in the ENU-based planning stack (lawnmower, future A*/VFH) sits on top of.

### `lawnmower.py`
- `generate_lawnmower_path(boundary_enu, swath_width_m, start_corner=None) -> (N,2) ndarray`
- Locked-in decisions from this module:
  - Boundary treated as an **axis-aligned bounding rectangle** (min/max of the 4 given ENU points) — not a rotated quadrilateral.
  - `swath_width_m` is a **required** arg, no default (flagged this deviated slightly from your literal answer of "give it a default" — I left it required since it's load-bearing; easy to add a default later if you want).
  - Sweep rows run parallel to the **longer** boundary dimension, stepping across the shorter dimension — minimizes turns.
  - Default `start_corner` = bbox corner closest to ENU origin (0,0); overridable.
  - Obstacles are **ignored** for now — full coverage over an assumed-free grid. Obstacle-aware routing is deferred to the VFH stretch goal.
  - Returns 2 waypoints per row (its endpoints), not densely sampled.

### `bearing.py`
- `haversine_distance(lat1, lon1, lat2, lon2) -> meters`
- `bearing_deg(lat1, lon1, lat2, lon2) -> degrees, compass convention [0, 360)`
- Operates on **raw lat/lon**, not ENU — this is for nodes needing a live GPS fix (e.g. the heading controller), consistent with the "bearing controller converts back via the GPS origin rosparam" decision in the architecture.
- Reuses `EARTH_RADIUS_M` from `gps_utils` so the two modules can't drift apart on Earth-radius assumptions.

### `heading_controller.py`
- `wrap_to_180(angle_deg) -> degrees in (-180, 180]`
- `compute_motor_commands(current_heading_deg, target_bearing_deg, base_speed=1.0, kp=1.0) -> (left_cmd, right_cmd)`, each clamped to `[-1.0, 1.0]`
- Locked-in decisions:
  - Output is normalized `[-1, 1]` per side (hardware-agnostic; ESP32-facing ROS node maps this to actual PWM).
  - Simple additive mixing: `turn = clip(kp * error_norm, -1, 1)`, `left = clip(base_speed - turn)`, `right = clip(base_speed + turn)`.
  - Takes `current_heading_deg` + `target_bearing_deg` directly and does the signed-error/wraparound math internally (caller doesn't need to handle e.g. 350°→10° wraparound).
- **Flagged, not yet verified**: positive heading error is wired to increase `right` relative to `left`. Whether that's actually a clockwise turn on the real rover depends on wheel wiring/motor polarity — verify during hardware bring-up. If backwards, it's a one-line sign flip (negate `kp` or swap `left`/`right` in the return).

### `mission_fsm.py`
- `MissionState` enum: INITIALIZING, SEARCHING, APPROACHING, COMFORTING, DELIVERING, REPORTING, RETURNING.
- `MissionEvent` enum: INIT_COMPLETE, TARGET_DETECTED, TARGET_LOST, TARGET_REACHED, COMFORT_COMPLETE, DELIVERY_COMPLETE, REPORT_SENT.
- `MissionFSM` — owns `state`, the active `Target` (or `None`), and time-in-state (via injectable `clock`, defaults to `time.monotonic`). `handle_event(event, target=None) -> MissionState` advances it; illegal (state, event) pairs raise `ValueError`.
- `Target` dataclass: `label`, `confidence`, `distance_m` — what the CV pipeline reports on detection.
- Locked-in decisions:
  - FSM does **not** gate on confidence/distance thresholds itself. `TARGET_DETECTED` is trusted as already-filtered by whatever publishes it (the CV node decides what counts as a real detection); the FSM just stores the `Target` and moves to APPROACHING.
  - `APPROACHING --TARGET_LOST--> SEARCHING` is defined (re-acquire), clearing `target`.
  - **No transition out of RETURNING yet** — what happens after the rover gets home (idle? re-arm?) hasn't been decided, so RETURNING is currently terminal. Add the transition once that's decided.
  - Pure Python, no ROS — same "core logic first" pattern as the other 3 modules. A future ROS node translates incoming messages (CV detections, GPS proximity checks, actuator "done" signals) into `MissionEvent` calls and publishes `.state`.

### `visual_servo.py`
- `Detection` dataclass: `offset_x_px` (signed horizontal pixel offset from image center, positive = right), `bbox_width_px`, `bbox_height_px`, `image_width_px`, `image_height_px`.
- `compute_target_bearing(current_heading_deg, detection, camera_fov_deg) -> degrees` — maps the pixel offset linearly to an angular correction (`offset / half_width * fov/2`), adds it to `current_heading_deg`, wraps via `heading_controller.wrap_to_180`. Output is a drop-in `target_bearing_deg` for `heading_controller.compute_motor_commands` — **no separate motor-mixing logic lives here**, it reuses the existing controller.
- `is_target_reached(detection, reached_area_ratio) -> bool` — fires `MissionEvent.TARGET_REACHED` once bbox area / image area crosses `reached_area_ratio`. Vision-only "close enough" proxy, no range sensor.
- Locked-in decisions:
  - `camera_fov_deg` and `reached_area_ratio` are **required, no defaults** — both are physical-rig properties (lens FOV, target size vs. camera geometry) that need calibrating per hardware, same reasoning as `lawnmower`'s required `swath_width_m`.
  - Only horizontal offset is used for steering (no vertical/pitch correction) — this drives ground-plane heading only, consistent with the rest of the stack being 2D/ENU-based.
  - This module drives the APPROACHING state; `MissionFSM.handle_event(TARGET_REACHED)` (from `mission_fsm.py`) is the caller's responsibility once `is_target_reached` returns `True` — not wired together yet, that's ROS-node/integration glue.

## Test status

53 tests passing across all 6 modules (`gps_utils`: 5, `lawnmower`: 12, `bearing`: 10, `heading_controller`: 9, `mission_fsm`: 9, `visual_servo`: 8). Run with:

```
.venv/bin/python -m pytest -q
```

## How to regenerate the validation plots

```
.venv/bin/python scripts/visualize_lawnmower.py
.venv/bin/python scripts/visualize_bearing.py
.venv/bin/python scripts/visualize_heading_controller.py
.venv/bin/python scripts/visualize_visual_servo.py
```

## Demo track: path planning + 3D simulation (in progress, not yet committed)

Separate from the build order above, there's an active push to get a visual, demoable simulation working for course presentations (a meeting demo, then a bigger "final review" ask). This is all currently **uncommitted in the working directory** — nothing in this section has been pushed to GitHub yet, by your explicit request ("don't commit this gif part yet, I'm not fully sold on it"). Don't commit any of it without checking first.

### `path_planning.py` (new paws_nav module, pulled forward from the VFH stretch goal)
- `CircleObstacle(center, radius_m)` / `BoxObstacle(min_corner, max_corner)` — obstacle primitives, ENU meters.
- `build_occupancy_grid(bounds, cell_size_m, obstacles, inflation_m=0.0)` — rasterizes obstacles onto a grid.
- `plan_path(start_enu, goal_enu, bounds, cell_size_m, obstacles, inflation_m=0.0) -> (N,2) ndarray` — 8-connected A* over the grid, Euclidean heuristic, simplified to direction-change waypoints only (same sparse-waypoint philosophy as `lawnmower`). Raises `ValueError` if start/goal are out of bounds, inside an obstacle, or the goal is unreachable.
- Locked-in decision: this is optimal **for the grid graph**, not exactly the true continuous-space shortest path — a coarse `cell_size_m` can look "steppy" even though it's optimal on that grid.
- 8 tests in `tests/test_path_planning.py`, all passing (61 total across the 7 core modules now).

### 3D simulation scripts (`nav/scripts/`, all uncommitted)
- `simulate_mission.py` — matplotlib 2D animation of the original SEARCHING→APPROACHING→COMFORTING mission (lawnmower + heading_controller + mission_fsm + visual_servo). Works, GIF at `mission_demo.gif`. Uses `nav/.venv` (matplotlib), no new deps.
- `simulate_pybullet_obstacle_course.py` — first PyBullet demo: Husky rover navigates around one block + one tree to a fixed goal via `path_planning.plan_path`. **Bug fixed**: heading update was accidentally multiplying turn rate by `DT`, making steering too weak to track closely-spaced A* waypoints, so the rover would overshoot and circle forever instead of converging — fixed by matching `simulate_mission.py`'s pattern (turn-rate term is a per-step update, not scaled by `DT`). Works now, GIF at `pybullet_obstacle_course.gif`.
- `simulate_pet_rescue.py` — **the one built for the presentation, current/working version.** Husky rover idles near 3 trees (`MissionFSM` in SEARCHING) until triggered — in `--live` mode, pressing SPACE fires `MissionEvent.TARGET_DETECTED`, plays a real dog bark (`afplay` on the mp3 asset, best-effort, falls back to a print if `afplay` is unavailable), and calls `path_planning.plan_path` to route around the trees to the pet's location. Rover then autonomously drives there (`heading_controller`) and fires `TARGET_REACHED` roughly `SAFE_STOP_DISTANCE_M` (1.5m) short of the pet, not on top of it. Run modes:
  - `conda run -n paws_sim3d python scripts/simulate_pet_rescue.py --live` — interactive GUI. **This is the one to run at the presentation.** Confirmed working end-to-end multiple times: window opens, controls respond, rover navigates and stops at a safe distance.
  - `conda run -n paws_sim3d python scripts/simulate_pet_rescue.py --save scripts/pet_rescue_demo.gif` — headless, auto-triggers after ~20 steps (no real keyboard in headless mode) using the pet's initial spawn position. Re-rendered and visually confirmed after every change below.
  - **Controls (settled on arrow keys, not mouse-drag)**: arrow keys move the pet (in fixed world/ENU directions, not camera-relative) while SEARCHING; SPACE triggers; **R fully resets** (rover, pet, and mission state all back to their starting positions) so you can run multiple cases without restarting the script. The pet is a plain static (mass=0) body now — mouse-drag was tried first (real mass + collision so PyBullet's built-in drag would work) but you found it hard to use, so it was replaced with arrow-key movement (`set_pet_pose` just repositions it directly each frame).
  - **Bug fixed — key detection**: `p.KEY_WAS_TRIGGERED` appeared to fire on more than one frame per physical press on this machine (likely OS key-repeat feeding into pybullet's event queue), which made the reset silently re-fire on the frame right after a SPACE trigger and undo it — looked exactly like "SPACE doesn't work after resetting." Fixed by doing manual rising-edge detection off `KEY_IS_DOWN` with our own previous-frame tracking instead (same reliable pattern the arrow-key movement already used).
  - **Bug fixed — silent failure**: when the pet is moved somewhere `plan_path` can't reach (inside a tree's inflated radius, or off the edge — though bounds are hard-clamped so that specific case can't happen via arrow keys), the failure message was only ever `print()`ed to the terminal, invisible to someone watching the PyBullet window. It now also shows as red on-screen text (`FAIL_MESSAGE_POS`) for ~3 seconds.
  - **Bug fixed — rover drove into the pet**: `TARGET_REACHED` used to fire once within `WAYPOINT_TOLERANCE_M` (0.3m) of the *last A\* waypoint*, which **is** the pet's exact coordinates — meaning the rover ended up almost on top of it. First fix attempt (larger tolerance only on the final waypoint index) didn't work because A*'s simplified path often bunches its last couple of waypoints close together near the goal, so by the time `wp_idx` reached the final index the rover was often already inside the safe radius. Real fix: check distance to the true goal (`self.goal`) every step, independent of which waypoint index is currently being chased. Verified stopping at ~1.49m against a target of 1.5m.
  - **Bug fixed — crash on window close**: `pybullet.error: Not connected to physics server` after closing the window, in two places — inside the `run_live` loop (`p.isConnected()` check has a race with the window actually closing) and in `run()`'s final unconditional `p.disconnect()`. Both now guarded (`except p.error` / `if p.isConnected()`).
  - **Status text repositioned**: moved from a spot that landed mid-screen (competing with the rover/trees) to `STATUS_TEXT_POS = [2.0, 2.0, 0.5]`, picked empirically by rendering a visible marker there and checking which world coordinate actually lands near the bottom of the frame -- pybullet debug text/lines don't show up in the offscreen `getCameraImage` captures used for GIF rendering, so this had to be verified with a substitute real-geometry marker, not the text itself.
  - Environment scaled up: `BOUNDS` is now 32×20m (was 20×14m), trees spread further apart (radius 2.0m, was 1.5m).
  - Camera: switched from a top-down view (`pitch=-75`) to a lower, more head-on start view (`pitch=-20`, `yaw=-40`). **Superseded below** — camera is now keyboard-controlled (WASD/Z/X) rather than mouse, and continuously tracks the rover's live position rather than staying fixed.
  - **Real dog model**: the orange sphere placeholder is now `13463_Australian_Cattle_Dog_v3.obj` (+ `.mtl` + 2 texture jpgs), loaded as a `GEOM_MESH` visual shape (no collision — still just a position tracked in Python, same as the sphere it replaced). Model authored Z-up in 3ds Max, which matches pybullet's world convention directly, no axis remapping needed. Scaled to `DOG_MODEL_SCALE = 1.2 / 38.6728` (~1.2m nose-to-tail) — bigger than real life (~0.7m) but comparable to the Husky's footprint, so it stays visible from the zoomed-out default camera instead of blending into the checkered ground (confirmed by rendering: at true-to-life scale it was essentially invisible from 26m out, even though a close-up test frame showed it loading correctly).
  - Design note flagged to you, not yet resolved: the pet is visible in the scene from frame 1 rather than being hidden until found — only the rover's *behavior* (idling until SPACE) demonstrates it doesn't "know" yet. Say the word if you want it actually hidden until triggered.
  - Design note flagged to you, not yet resolved: moving the pet into a tree's footprint is currently handled by *failing gracefully* (red message, stays in SEARCHING) rather than being *prevented* (e.g. clamping arrow-key movement the way bounds already clamp it). Say the word if you'd rather it be prevented outright.

#### Update: keyboard camera control, onboard camera feed, faster rover
- **Keyboard-controlled 3rd-person camera** (WASD orbit/tilt, Z/X zoom) replaces mouse/trackpad control, which wasn't reliable to use. The script re-asserts its own tracked yaw/pitch/distance every frame via `p.resetDebugVisualizerCamera`, which as a side effect overrides/cancels native mouse-drag — this is intentional, not a bug, given the reason for the switch. The camera's look-at target now continuously tracks the rover's live position (`sim.pos`) every frame rather than staying fixed, which also satisfies a professor request for an easy way to get a close-up view of the rover — zoom in with `Z` and it stays centered on the rover as it moves.
- **Onboard rover camera feed**: a second, independent render (`render_onboard_camera`, a separate `p.getCameraImage()` call using `p.computeViewMatrix`, not the debug visualizer) from a position mounted just above and forward of the Husky's body origin, oriented along its heading. Displayed live in its own OpenCV window (`cv2.imshow`, updated every sim step) alongside the main PyBullet window — PyBullet has no built-in second-viewport/picture-in-picture feature, so this pairs its core off-screen rendering primitive with OpenCV for actual display. Required adding `opencv` to the `paws_sim3d` conda env.
- **Onboard camera pan/tilt** (`I`/`K` tilt up/down, `J`/`L` pan left/right): swivels the onboard feed's look direction independent of the rover's own heading (like panning a mounted camera, not turning the vehicle), clamped to ±90° pan / -45°..+45° tilt. At extreme pan/tilt angles you can see part of the Husky's own chassis in frame — expected given how close the camera is mounted, not a bug.
- **Rover sped up**: `SIM_SPEED_MPS` 1.5 → 4.0 (~2.7x). **No real spec for this was in the PDR pages reviewed** — this is a placeholder faster value, not a sourced number; replace it if the real UGV02 top speed turns up. **Bug this introduced and fixed**: at the higher speed, one simulation step's travel distance (0.4m) exceeded `WAYPOINT_TOLERANCE_M` (0.3m), so the rover could overshoot a waypoint in a single step without the distance check ever registering "close enough" — same failure mode as the original turn-rate circling bug, different trigger. Fixed by raising `WAYPOINT_TOLERANCE_M` to 0.6m, comfortably above the new per-step distance. Re-verified: successful run, graceful-failure-on-bad-spot, and multi-round reset all still work correctly at the new speed.
#### Update: satellite/GPS overhead view
- **New live window**: `render_satellite_view()` renders a fixed top-down `p.getCameraImage()` (same real-scene-render approach as `render_onboard_camera`, not a separate schematic map) centered on `SATELLITE_CENTER` (the middle of the full 80x60m `BOUNDS`), at a fixed altitude (`SATELLITE_CAM_HEIGHT_M = 80.0`) chosen with `SATELLITE_CAM_FOV_DEG = 45.0` so the whole `BOUNDS` area fits in frame with ~10% margin on both axes (visually confirmed by rendering a test frame). Unlike the 3rd-person and onboard cameras, it does **not** track the rover -- stays framed on the whole mission area throughout, per your explicit choice over a rover-following alternative. Shown in a third `cv2` window (`Satellite View`), throttled the same way as the onboard feed (`SATELLITE_RENDER_EVERY_N_STEPS = 5`) since a full-scene render costs ~115-180ms regardless of window size -- same bottleneck `render_onboard_camera`'s docstring already documents.
- **Search-phase trail markers (new)**: trail markers previously only dropped during APPROACHING (the drive-to-pet leg); the autonomous SEARCHING sweep left no trail at all, which would have made the new overhead view show almost nothing during the search phase -- the part of the mission the view is most meant to convey coverage of. Now dropped during SEARCHING too (same `TRAIL_MARKER_EVERY_N_STEPS` cadence, both `--live` and headless `--save`), colored yellow (`TRAIL_COLOR_SEARCH`) vs. the existing blue for the approach-to-pet trail (`TRAIL_COLOR_APPROACH`), via a new `color` param on `drop_trail_marker()`. Cleared correctly on R-reset (added to the same `marker_ids` list as everything else).
- **Verified**: syntax-checked, full 61/61 core test suite still passes (this touches only `scripts/simulate_pet_rescue.py`, no `paws_nav` module changes), a short headless `--save` run (120 steps) completes cleanly end-to-end, and `render_satellite_view()` was called directly (headless, `p.DIRECT`) with a rendered frame saved and visually inspected -- confirms the whole `BOUNDS` area is in frame, the base marker/rover/obstacle cluster are correctly positioned and sized, and dropped trail markers appear.
- **Two bugs found from your own `--live` run and fixed** (I don't have a way to screenshot your actual display from this environment -- a `screencapture` attempt only captured an empty desktop, not the real PyBullet window, so this round was fixed from your description + my own headless re-verification, not something I saw myself):
  - **Built-in preview panel flicker**: PyBullet's GUI window has its own built-in RGB/depth/segmentation preview panel (left side of the main 3D view) that mirrors whatever image `getCameraImage()` last captured. With both the onboard and satellite feeds calling it every render cycle, that panel flickered between the two. Fixed with `p.configureDebugVisualizer(p.COV_ENABLE_RGB_BUFFER_PREVIEW/DEPTH_BUFFER_PREVIEW/SEGMENTATION_MARK_PREVIEW, 0)` right after `p.connect(p.GUI)` in `run()` -- disabled outright rather than just filtered to one feed, since both feeds already have their own dedicated `cv2` windows and the panel was redundant either way.
  - **Dog invisible from directly overhead**: confirmed by computing its expected pixel position and inspecting that exact spot in a rendered frame -- the dog's real top-down silhouette (its back) is only ~0.3m wide at the model's current 1.2m-nose-to-tail scale, next to invisible from the satellite view's 80m altitude even though it looks right-sized in the 3rd-person/onboard views. Fixed by adding a small bright-magenta ground disc (`pet_marker_id`, 0.5m radius) that tracks the pet's live position alongside the dog mesh -- `build_world()` now returns it, `set_pet_pose(pet_id, pet_marker_id, pos)` moves both together, and both `run_live` call sites (reset, arrow-key move) were updated. Didn't resize the dog model itself since that's already tuned for the other two views. Re-rendered and visually confirmed the marker shows up exactly where expected.
- **Confirmed by you in the actual `--live` GUI window**: both fixes (preview-panel flicker gone, pet marker visible in the satellite view) look correct. Satellite/GPS overhead view is done.

#### Update: pet wandering (`--live` only)
- **New `PetWanderer` class**: the pet now moves on its own while SEARCHING instead of sitting static until arrow-keyed. Confined to `SEARCH_AREA_BOUNDS` (the same 40x30m forest the autonomous sweep covers, per your explicit choice) and routed around obstacles via the same `path_planning.plan_path` A* the rover itself uses (reusing `_drop_short_segments` too) — not a raw random walk — so it can never wander through a tree/rock and never strands itself somewhere `trigger_pet_sound` can't route to. Picks a random valid target (rejection-sampled against obstacle footprints), plans a path to it, follows it at `PET_WANDER_SPEED_MPS` (1.2 m/s, slower than the rover), then picks a new target on arrival, repeating indefinitely.
- **Arrow keys kept as an override**, per your explicit choice: holding one moves the pet manually (`PetWanderer.cancel()` drops the current wander path so the next release picks a fresh target from wherever it was left, rather than resuming a stale route). Manual movement is now clipped to `SEARCH_AREA_BOUNDS` rather than the old full `BOUNDS` — needed so a manual move can never leave the pet somewhere the wander's own planning (also confined to `SEARCH_AREA_BOUNDS`) would immediately fail to route from once released. This is a small behavior change from before wandering existed (arrow keys used to allow the full 80x60m world); flagging in case you specifically relied on that wider range for a demo case.
- Didn't touch headless `--save` mode — the pet still stays fixed at `INITIAL_PET_POS` there, matching prior behavior; wandering only matters for the interactive demo.
- Didn't add heading-based mesh rotation (the dog still doesn't visually turn to face its travel direction, same as before wandering existed) — the raw OBJ's local "forward" axis isn't established anywhere in this codebase, and guessing wrong risked shipping a mesh that appears to moonwalk. Flagged as a known follow-up, not attempted blind.
- **Verified headlessly** (no way to screenshot the live GUI from this environment, per the earlier satellite-view session): direct `PetWanderer` smoke tests via `.step()` in a loop, 5 independent trials of 150s each — average pace consistently ~1.1-1.14 m/s (close to the 1.2 m/s target, small gap from per-waypoint-transition pauses and how convoluted a given random route through the obstacle clusters happens to be), obstacle clearance always positive (never inside a true obstacle radius, 0.28-0.4m margin observed), always stayed within `SEARCH_AREA_BOUNDS`. Full 61/61 core test suite and a headless `--save` smoke run both still pass. **Not yet seen running live** — check that the wandering motion looks natural and the arrow-key override still feels responsive before considering this fully done.

### Why a separate conda env (`paws_sim3d`)
PyPI only ships **Linux** wheels for `pybullet` — pip always tries to compile from source on macOS, and that source build fails here (Bullet's C++ doesn't compile cleanly with the current Xcode/clang). conda-forge ships prebuilt macOS binaries, so PyBullet lives in a separate conda env, not `nav/.venv`:

```
brew install miniforge   # already done
conda create -n paws_sim3d -c conda-forge python=3.12 pybullet numpy pillow   # already done
conda run -n paws_sim3d python scripts/simulate_pet_rescue.py --live
```

`nav/.venv` (matplotlib/pytest/numpy, used by everything else in this file) is untouched and still works independently.

**Aside, unrelated to pybullet but worth knowing**: mid-session, `brew install gh` triggered a Homebrew auto-update that removed the `python@3.14` formula `nav/.venv`'s symlinks point at, breaking that venv. Reinstalling `brew install python@3.14` fixed it without needing to recreate the venv. If `.venv/bin/python` ever comes up broken again after a `brew` operation, that's the likely cause and fix.

## Mid-Year Design Review (MDR) target — what the simulation needs to become

Everything built so far (the pet-rescue demo) was scoped for a single weekly presentation and is explicitly **not** the target for the Mid-Year Design Review. This section is the authoritative statement of what the MDR simulation needs to do, so it doesn't get lost or re-derived incorrectly later.

**The workflow the simulation must support:**
1. User provides three inputs to start a mission: a picture of the dog, its last known location, and a search area. **Update:** this almost certainly means the operator provides these *through the dashboard website* (see the dashboard bullet below), not a standalone CLI/config mechanism this codebase invents on its own — mission input and dashboard telemetry are now treated as two directions of the same integration, not separate work items. Not yet confirmed with the dashboard teammate, but treat this as the working assumption until told otherwise.
2. Rover **autonomously** searches the area (no manual keypress-triggering of a pre-placed target the way the current demo works).
3. ~~Detection is driven by an actual (simulated) detection pipeline + camera... real vision-based steering... not a straight line to known coordinates~~ — **done**, see the "Dashboard + detection integration" and "Camera-based maneuvering" sections below.
4. ~~Once found: the "after finding" process (approach, feed, report, return)~~ — **done**, see the "After-finding process + search re-sweep" section below. Originally deferred, then explicitly requested and built once your teammates advised doing so.

**Other required changes from the current demo:**
- ~~Larger environment than the current 32×20m~~ — **done**, see the autonomous-search session's environment rework (`BOUNDS` now 80×60m).
- ~~Both the rover and the pet move around the environment~~ — **done**, see the pet-wandering session note.
- ~~A satellite/GPS-style overhead view of the mission~~ — **done**, see the satellite-view session note.
- ~~Integration with an existing "automation and mapping pipeline"~~ — **resolved, was a wording mix-up**: this referred to the current demo's own search→detect→approach flow (already built), not a separate external system. No unknown integration surface here after all.
- **A teammate is separately building a real, picture-based detection pipeline** that will eventually plug into this codebase's movement/navigation logic. Not built yet, not this codebase's responsibility to build — but the navigation code should expose a clean interface for it to plug into later (see plan below). **As of this note, you haven't yet made contact with this teammate about it** — worth doing soon, since the whole "swappable interface" plan depends on knowing the real pipeline's actual input/output shape eventually.
- ~~Operator dashboard integration~~ — **done, wired end-to-end and confirmed working live by you.** A different teammate (Samantha) built a website that acts as an operator's dashboard, merged into this codebase as `paws-dashboard/` on `feature/dashboard-sim_integration`. It's now a real bidirectional integration between the sim and her dashboard, launched together with one command (`./run_demo.sh` at the repo root). Full detail, including a significant multi-hour crash investigation and its fix, is in the **"Dashboard + detection integration"** section below — that section is the authoritative reference if this needs to be touched again. Short version of what's live now:
  - Real GPS position + path (the map is no longer a random walk)
  - Real mission state + human-readable event log
  - Real speed telemetry
  - Real onboard camera feed (replaces her laptop webcam)
  - **Real YOLO detection** running on that camera feed (not a simulated/ground-truth stand-in — literally her own YOLOv8n model, reused, pointed at the sim instead of a webcam)
  - **Auto-trigger**: the rover interrupts its search and approaches the pet on its own once the camera sees it, no SPACE press needed (SPACE still works as a manual backup)
  - Real distance-to-pet field (new UI element, didn't exist in her original dashboard)
  - Still not done: the mission-input form (photo/last-known-location/search-area submission) doesn't exist on either side yet, and manual-override buttons are still no-ops. Both still need a conversation with Samantha, and are now their own tracked line in the gap table.
- **ROS1 integration must be complete before the MDR presentation**, confirmed by the user this session — not just an eventual "someday" item. Per the project's build order at the top of this file, nothing has been wrapped in a ROS1 node yet; all of `paws_nav/` is still pure Python core logic with ROS glue deliberately deferred throughout. This is a substantial chunk of remaining work that hadn't been on the MDR-specific radar until now.

**Explicit long-term intent, stated by the user:** the simulation should be built so that once it's all working correctly, it can be connected to the *actual* rover fairly easily once that's fully built — i.e., the sim isn't just a presentation prop, it's meant to validate logic that transfers to real hardware. This matches the project's existing "pure Python core logic first, hardware/ROS glue deferred" philosophy — the answer is to keep detection/steering/mission logic in plain Python modules (like the rest of `paws_nav/`) that don't know or care whether their inputs come from PyBullet's simulated camera or a real Pi Camera + Hailo accelerator, so swapping the input source later doesn't require rewriting the logic itself.

**Is PyBullet still the right tool for this?** Yes, no reason to switch: it's already free/cross-platform, capable of physics + camera rendering (used for both the onboard and this week's planned satellite view), and — critically — none of the actual navigation/detection/mission logic needs to know it's running inside PyBullet at all, since that logic lives in plain Python modules (`mission_fsm.py`, `path_planning.py`, `heading_controller.py`, `visual_servo.py`, and whatever detection module gets built) that PyBullet just calls into. That separation is exactly what makes the "connect to the real rover later" goal achievable — the simulation is a swappable front-end, not something the core logic is welded to.

**Honest gap assessment against this target, as of this note:**
| Requirement | Status | Rough effort |
|---|---|---|
| Larger environment | **Done** | — |
| Rover moves autonomously (no keypress trigger) | **Done** — autonomous lawnmower sweep, obstacle-routed leg by leg, SPACE still interrupts to the pet | — |
| Pet moves autonomously | **Done** (`--live` only — see "Update: pet wandering" note below) | — |
| Real detection pipeline + camera-based maneuvering | **Done.** Real YOLOv8n on the rover's actual onboard camera feed auto-triggers the search interrupt, and the approach itself now steers off the live detection's bounding box (`visual_servo.compute_target_bearing`) instead of a straight A* line to known coordinates, falling back to A* path-following whenever the pet isn't currently visible. | — |
| Satellite/GPS overhead view | **Done**, confirmed working in `--live` | — |
| Integration with the existing automation/mapping pipeline | Resolved — was a wording mix-up, no real integration surface (see bullet above) | — |
| After-finding process (comfort, deliver water, report, return) | **Done** — drives mission_fsm's COMFORTING/DELIVERING/REPORTING/RETURNING states, none of which anything had ever exercised before this. See the dedicated section below. | — |
| **Dashboard integration**: telemetry (GPS/path, mission state/events, speed, distance-to-pet, live camera feed, real detection) | **Done**, confirmed working live, launched together via `./run_demo.sh` | — |
| **Dashboard integration**: manual override (drive buttons + RETURN_HOME) | **Done**, confirmed working live | — |
| **Dashboard integration**: mission-input form (photo/last-known-location/search-area) | **Explicitly moved to stretch goal, not an MDR target**, per your instruction. Not started — needs a conversation with Samantha, since her side of the app needs a new form/route too. | Deferred until after MDR |
| **ROS1/2 integration** | **Not started.** You want the code written and kept ready, but confirmed this is **not** an MDR goal (supersedes an earlier note in this file that had it flagged as MDR-required) — do this after MDR. | Deferred until after MDR |

Bottom line: as of this note, **everything targeted for MDR is done and demo-ready** — autonomous search (with re-sweep if the pet isn't found), pet wandering, satellite view, real detection with camera-based auto-trigger and vision-guided maneuvering, the full after-finding sequence (comfort/deliver/report/return), and the full dashboard integration including manual override. What's left (mission-input form, ROS1/2) is explicitly deferred to after MDR, per your instruction.

### Build plan for detection: superseded — real detection shipped instead of a simulated stand-in

This section originally planned a **simulated stand-in** (fake-but-realistic bounding boxes derived from ground-truth object positions) as a bridge until a teammate's real detection pipeline was ready. That plan is superseded: real detection shipped directly, using Samantha's already-working YOLOv8n model (from her dashboard) pointed at the sim's onboard camera instead of a real webcam — see the **"Dashboard + detection integration"** section below for the full build. This is arguably a better outcome than the original plan (real ML inference, not a synthetic proxy) and it means step 2 below never needed to be built.

What's still true from the original plan, and still not done:
- Step 3 (camera-based **maneuvering**) — `visual_servo.py`/VFH-style steering that follows the detected bounding box the whole way in, rather than the current behavior (detection triggers the interrupt, then the rover A*-paths straight to the pet's known ENU coordinates, same as SPACE always did). The detection/trigger half of this plan is done; the steering half is the remaining piece.
- The `detect_animals(camera_image) -> list[Detection]` clean-boundary idea (step 1) was effectively achieved a different way: `detection_worker.py`'s `detect_animal()` function is that boundary in practice, just shaped around the dashboard's existing `detection_update` dict format rather than `visual_servo.py`'s `Detection` dataclass. Worth reconciling the two shapes if/when the maneuvering piece gets built, so `visual_servo.py` can consume real detections directly.
- Your teammate's separate real (picture-based) hardware pipeline is still not built and you still haven't made contact with them about it — unrelated to the YOLO work above, which came from Samantha's dashboard, not that teammate.

## Dashboard + detection integration (built this session, presenting tonight)

**Not committed as of this note** — everything below is sitting in the working directory on `feature/dashboard-sim_integration`: `nav/scripts/simulate_pet_rescue.py`, `nav/scripts/detection_worker.py` (new file), `paws-dashboard/app.py`, `paws-dashboard/static/script.js`, `paws-dashboard/static/style.css`, `paws-dashboard/templates/index.html`, and `run_demo.sh` (new file, repo root). Check `git status` on resume rather than assuming from this file.

### What's running: three processes, one command

`./run_demo.sh` (repo root) launches all three in the right order and opens the dashboard in your browser automatically:

1. **`paws-dashboard/app.py`** — Samantha's Flask-SocketIO dashboard server. Started first; everything else waits for it to actually respond before starting.
2. **`nav/scripts/detection_worker.py`** — a new, standalone script. Connects to the dashboard as a Socket.IO client, receives the sim's onboard camera frames, runs real YOLO detection (Samantha's own `yolov8n.pt`) on them, sends results back. **Deliberately its own process, not folded into the sim or the dashboard** — see "The crash" below for why that's required, not a style choice.
3. **`nav/scripts/simulate_pet_rescue.py --live --dashboard-url http://127.0.0.1:5001`** — the sim itself, started last.

All three run in the `paws_sim3d` conda env (Flask/Flask-SocketIO/opencv/torch/ultralytics/websocket-client were all pip-installed into it this session, alongside the pybullet/numpy/pillow it already had).

Manual equivalent, if you ever need to run pieces individually instead of `./run_demo.sh` (e.g. to watch one process's own terminal output directly):
```
cd paws-dashboard && conda run -n paws_sim3d python app.py
cd nav && conda run -n paws_sim3d python scripts/detection_worker.py --dashboard-url http://127.0.0.1:5001
cd nav && conda run -n paws_sim3d python scripts/simulate_pet_rescue.py --live --dashboard-url http://127.0.0.1:5001
```
**Order matters** — dashboard first, then the detection worker (or it has nothing to connect to), then the sim last.

### How the sim talks to the dashboard: a Socket.IO client/server relay

The sim connects to the dashboard as a plain `python-socketio` **client** (`connect_dashboard()`/`emit_dashboard_telemetry()`/`emit_dashboard_event()`/`emit_dashboard_frame()` in `simulate_pet_rescue.py`). This replaces Samantha's original `simulated_rover_worker` (now disabled by default server-side — see `ENABLE_FAKE_TELEMETRY`/`PAWS_FAKE_TELEMETRY` in `app.py` — her original random-data behavior is still available by setting that env var, e.g. to demo the dashboard standalone with no sim running).

**Non-obvious gotcha, cost real debugging time**: a Socket.IO client's `emit()` only reaches the *server's* event handlers — it does **not** automatically reach other connected clients (browsers). Getting real data to actually show up in the browser required adding explicit relay handlers server-side in `app.py` (`handle_gps_update_from_sim`, `handle_telemetry_update_from_sim`, `handle_mission_update_from_sim`, `handle_mission_event_from_sim`, `handle_onboard_frame_from_sim`, `handle_detection_update`) that receive from the sim and re-broadcast (`socketio.emit(..., skip_sid=request.sid)`) to browsers. `detection_update` is broadcast to *everyone*, deliberately including the sim itself (no `skip_sid`) — the sim listens for its own broadcast to decide on auto-triggering (see below).

What's wired and confirmed working live:
- **Real GPS position + path**: `sim.pos` (ENU) converted to lat/lon via `gps_utils.enu_to_latlon`, anchored at Samantha's own placeholder origin (42.3868, -72.5301) so the map still centers correctly. The dashboard's Leaflet map already auto-draws a route polyline from repeated `gps_update` events (her own pre-existing code) — feeding it real positions turned this from a random walk into the actual sweep pattern, no client-side changes needed for that part.
- **Real mission state + event log**: our actual `MissionFSM.state.name`, not Samantha's own simplistic consecutive-detection counter. Human-readable `mission_event` messages fire on real FSM transitions (`DASHBOARD_TRANSITION_MESSAGES` dict).
- **Real speed**: computed from position delta between throttled telemetry emits (`DASHBOARD_EMIT_EVERY_N_STEPS`, ~1/sec).
- **Real distance-to-pet**: new field (`distance_to_pet_m` on `telemetry_update`), `None`/`"-- m"` until a target is actually known (post-trigger), computed from `sim.goal`. Needed a new metric card in `index.html` (6-column `metric-grid`, was 5) plus a `script.js` handler — didn't exist anywhere in Samantha's original dashboard.
- **Real onboard camera feed**: the `<img id="camera-feed">` no longer points at her `/video_feed` webcam route at all (removed from `index.html`) — it's populated purely by `onboard_frame` socket events carrying base64 JPEG from the sim's `render_onboard_camera()`.
- **Real YOLO detection + auto-trigger**: see next section, it's the one with the real story.

Fields with no real basis in the sim (battery, signal, temperature, ultrasonic, ambient light, water, distress score) are sent as fixed placeholders (`DASHBOARD_PLACEHOLDER_TELEMETRY`) by the sim's own emitter now, not Samantha's random worker — steady numbers read better than flickering fake ones, and this avoids the sim's real fields and her fake ones fighting over the same `telemetry_update` payload.

### Real YOLO detection: the crash, and why detection runs in its own process

This ate most of the session's time and is worth preserving in full, because the fix is non-obvious and easy to accidentally undo.

**The goal**: point Samantha's existing YOLOv8n model (`paws-dashboard/yolov8n.pt`, already trained on dog/cat among other COCO classes) at the sim's onboard camera frames instead of a real webcam, and use its output to auto-fire the same search-interrupt that SPACE has always triggered manually.

**The obstacle**: running `model.predict()` **segfaults**, reliably, depending on what else shares the process. Tried, in order, and ruled out one at a time via direct reproduction:
1. Running detection inline in the sim's own process (`simulate_pet_rescue.py`) — crashes as soon as a real `cv2.imshow()` GUI window is involved (confirmed: fine in headless `p.DIRECT` mode, breaks the instant a live `--live` window exists).
2. Running detection in the dashboard's own process (`app.py`), from inside a Flask-SocketIO request-handler thread — crashes on the very first `predict()` call, even single-threaded (`torch.set_num_threads(1)`), even pre-warmed on the main thread before the server starts taking requests.
3. Running detection in a **separate standalone script**, the one shape that should have been safe — still crashed the first time it processed a real received frame, regardless of which thread called `predict()` (routing frames through a `queue.Queue` so only the true main thread ever called `predict()` did **not** fix it), and regardless of import order (importing torch before vs. after connecting Socket.IO did **not** fix it either — despite briefly appearing to, in isolated tests that didn't include a real frame; both were tested and ruled out with focused repro scripts, not guessed).

**Root cause, pinned down by direct isolated reproduction**: `cv2.imencode`/`cv2.imdecode` (OpenCV's JPEG codec) and `torch`'s `model.predict()`, **anywhere in the same process**, crash — no threading, no Socket.IO, no pybullet required to reproduce it; a bare "encode a frame, decode it, then predict" script in a plain Python shell crashes every time. Likely some native library conflict specific to this machine's torch 2.2.2 CPU build (an Intel Mac — PyTorch stopped shipping newer wheels for Intel Macs, so this old version is the ceiling here; confirmed via `pip index versions torch`) and OpenCV's platform JPEG codec sharing process memory. Not fully diagnosed beyond that; this is a working isolation, not a root-cause fix.

**The actual fix**: decode with **Pillow** (`Image.open`) instead of `cv2.imdecode` — a completely different native codec path, confirmed via the same direct-repro method to never crash. `detection_worker.py` never calls any cv2 JPEG function at all; the sim's own `emit_dashboard_frame()` still uses `cv2.imencode` to send frames out, but that's fine since the sim's process never runs `predict()`.

**Why detection is its own process at all, given the actual fix was about the codec, not the process boundary**: kept as its own process anyway (not folded back into the dashboard or the sim) so a crash there — this or some other one — can't take down the dashboard server or the live sim window with it. Cheap insurance given how fragile this turned out to be.

`nav/scripts/detection_worker.py`'s module docstring has the full version of this story — read it before touching that file, especially before "simplifying" it back toward cv2 or moving detection into another process.

### Two real bugs found and fixed along the way

- **SPACE silently failing when the pet was visibly right next to the rover**: `PetWanderer` picked wander targets using a smaller obstacle clearance (`PET_WANDER_INFLATION_M`, was 0.5m) than the rover's own path-planner uses to actually reach it (`INFLATION_M`, 1.0m). The pet could end up standing somewhere that looked completely clear but fell inside the rover's *larger* planning buffer around a nearby obstacle, so `trigger_pet_sound` always failed there with "inside an (inflated) obstacle" even though nothing looked wrong on screen. Fixed by setting `PET_WANDER_INFLATION_M = INFLATION_M` — anywhere the pet can stand is now guaranteed reachable by the rover.
- **Port 5000 conflicts with macOS's own AirPlay Receiver** (`ControlCenter`) — a well-known Mac gotcha, default-enabled on most Macs, that would have silently broken the dashboard at the worst possible time. Moved to port 5001 in `app.py` (and everywhere else that references it — `run_demo.sh`, this file).

### Auto-trigger threshold tuning — expect to retune live, don't assume the numbers below are final

`AUTO_TRIGGER_CONSECUTIVE_DETECTIONS` and `AUTO_TRIGGER_MIN_CONFIDENCE` (top of `simulate_pet_rescue.py`, near the detection-state wiring) started at 3 detections / 55% confidence (matching Samantha's own dashboard debounce), and were loosened twice live, in front of you, based on real observed failures:
- 3/55% → 2/40%: a live run showed a real "Dog" detection appear on the dashboard that never triggered anything.
- 2/40% → **1/40%** (current): the dog passed through the onboard camera's frame **four separate confirmed times** and still never auto-triggered; you had to press SPACE manually on the fifth.

The actual cause wasn't the specific numbers — it's that requiring a *streak* is fragile here: the full round trip (sim renders a frame → network → `detection_worker`'s YOLO `predict()` → network back) takes long enough, combined with the onboard camera's narrow 70° FOV and the rover constantly moving/turning during SEARCHING, that two genuinely-positive detections rarely land back-to-back before an intervening frame (taken after the dog already left frame) reports "not detected" and resets the streak to zero. Dropping the requirement to a single confident detection fixed it — confirmed working live after this change. The dog/cat class filter in `detect_animal()` (`YOLO_CLASSES`) already rejects the misclassifications seen during feasibility testing (e.g. "frisbee" at close range, "horse" at long range), so a single hit that reaches the threshold check has already cleared a real bar, not a coin flip.

If this needs retuning again: check the "Confidence"/"Detected" fields on the dashboard's camera panel first (that's what let us diagnose "detecting fine, just not triggering" vs. "not detecting at all" quickly) before assuming the pipeline itself is broken.

### Manual override + RETURN_HOME (done, second session after the marathon one)

Dashboard's FORWARD/BACKWARD/LEFT/RIGHT/STOP/RETURN_HOME/EMERGENCY_STOP buttons now actually drive the rover, not just log a confirmation. `app.py`'s `handle_manual_command` relays `manual_command` on to the sim (same client/server relay pattern as everything else); the sim registers `dashboard_sio.on("manual_command")`, writing into a `manual_control` dict the main loop reads each step (same "callback writes a flag, main thread acts on it" pattern as `detection_state`).

- **FORWARD/BACKWARD/STOP are sticky** — persist every step until a different command arrives, since dashboard clicks are one-shot events, not held-key/mousedown-mouseup pairs, and continuous drive-until-told-otherwise is the right behavior for those.
- **LEFT/RIGHT are a single bounded turn per click (`MANUAL_TURN_STEP_DEG`, 30°), not sticky.** Built sticky first (continuous rotation until told otherwise, matching FORWARD/BACKWARD) — **live-tested and found wrong**: clicking LEFT once and having the rover spin indefinitely reads as broken, not "still turning." Fixed to a one-shot nudge; still engages `teleop_active` (pauses autonomous stepping, or the very next autonomous step would instantly overwrite the turn) but deliberately doesn't touch the sticky FORWARD/BACKWARD/STOP `command`, so you can steer while driving forward.
- **RETURN_HOME**: new `PetRescueSim.start_return_home()` plans a path back to `ROVER_START` via the same `plan_path` A* everything else uses, and takes over `step()` with it (`self.manual_return_active`), interrupting whatever the rover was doing. Doesn't touch the FSM state itself (mission_fsm's `RETURNING` state isn't reachable from here — no transitions defined for it from arbitrary states).
- **EMERGENCY_STOP** is currently just a hard STOP (same mechanics as STOP), flagged distinctly in logs/events but not a separate safety-critical mode.
- **Real bug found and fixed**: `start_return_home()` initially circled forever a few dozen cm short of `ROVER_START` instead of ever arriving. Root cause was in `_advance_along_path()` itself (pre-existing, not new code) -- the "crossed past the waypoint" fallback that prevents circling at higher speeds was only ever applied to *intermediate* waypoints, not the final one, because nothing before RETURN_HOME ever needed to converge precisely on a specific final point with no other stopping condition (pet-approach stops early via `SAFE_STOP_DISTANCE_M`; search-leg endpoints are usually approached at an angle that lands within tolerance anyway). At this rover speed, one step's travel (0.4m) exceeds `WAYPOINT_TOLERANCE_M` (0.3m), so without the fallback the final waypoint could never be reached, only orbited. Fixed by removing the `has_next` guard so the crossed-past fallback applies to every waypoint including the last. Verified: reaches home in ~7 simulated seconds now; full headless regression (`--save`) still reaches `COMFORTING` correctly, no regression to search-leg or pet-approach behavior.
- Interaction fix: both `trigger_pet_sound` (SPACE) and the auto-trigger now explicitly clear `manual_control["teleop_active"]` on success -- without this, the FSM would move to APPROACHING but the loop would keep applying manual commands instead of ever running the (visual or path-following) approach logic.
- Confirmed working live by you, including RETURN_HOME.

### Camera-based maneuvering (done, same session)

The approach phase now steers using the live camera detection's bounding box (`visual_servo.compute_target_bearing`) instead of always following the planned A* path's own bearing -- the piece flagged as still-missing in the "Build plan for detection" section above, and an explicit MDR requirement ("camera used both to detect and to maneuver toward it... not a straight line to known coordinates").

- `detection_worker.py`'s `detect_animal()` now also returns bounding-box screen position (`offset_x_px`, `bbox_width_px`, `bbox_height_px`, `image_width_px`, `image_height_px`), matching `paws_nav/visual_servo.py`'s existing `Detection` dataclass shape exactly -- that module was written months ago for this purpose and sat unused until now.
- `PetRescueSim.step()` takes an optional `visual_bearing_deg`; when APPROACHING and a detection has arrived within `VISUAL_SERVO_FRESHNESS_S` (1.0s) saying the pet is currently visible, `run_live` computes a bearing via `compute_target_bearing` and passes it in, calling a new `_advance_visual()` (steers toward that bearing, doesn't touch `self.path`/`wp_idx` at all). Otherwise (stale or no detection) falls straight back to the existing `_advance_along_path()` -- camera-based maneuvering is additive, not a replacement; losing sight of the pet mid-approach doesn't strand the rover, it just resumes path-following toward the same goal.
- The **stop condition stays ground-truth/distance-based** (`SAFE_STOP_DISTANCE_M`), deliberately not swapped for a vision-based one (e.g. bounding-box area via `visual_servo.is_target_reached`) -- that check is already tested and reliable, and camera-based maneuvering only needed to replace *steering*, not *arrival*, to satisfy the MDR requirement.
- Accounts for onboard camera pan (`onboard_pan_deg`, the IJKL controls) when computing the bearing -- if the camera's been panned away from straight-ahead, the detection's pixel offset is relative to the panned view, not the rover's own heading, and would steer the wrong way without this.
- Verified: bearing computation tested directly (positive offset -> positive/rightward bearing correction, confirmed numerically), full headless regression still passes, confirmed working live by you.

### After-finding process + search re-sweep (done, later session, committed as `6c36546`)

Drives `mission_fsm.py`'s COMFORTING/DELIVERING/REPORTING/RETURNING states -- all defined since early in the project, none ever exercised before this (the demo used to just stop the instant COMFORTING was reached). Your spec, built as given: comfort (instant) -> deliver water (7-10s timed dwell) -> report (pet's real coordinates, shown 5s) -> pet "rescued" (hidden) -> auto-return home.

- `PetRescueSim` gained `_step_comforting`/`_step_delivering`/`_step_reporting`/`_step_returning`, dispatched from `step()` alongside the existing SEARCHING/APPROACHING handling.
- **COMFORTING**: instant pass-through (no distinct timer was specified) straight into DELIVERING via `COMFORT_COMPLETE`.
- **DELIVERING**: holds for `np.random.uniform(*DELIVERY_DURATION_RANGE_S)` (7.0-10.0s, randomized per mission so repeats don't look mechanically identical) -- a simple timed dwell standing in for the real water-dispenser hardware, since there's no dispense-complete signal to wait on in sim. Shown on screen and would show on the (now-removed, see below) status label as "DELIVERING WATER TO THE PET."
- **REPORTING**: builds `sim.report_message` from the pet's real coordinates (`gps_utils.enu_to_latlon(*self.goal, ...)`) the instant DELIVERING ends, then holds it for `REPORT_DISPLAY_DURATION_S` (5.0s) -- both on screen and as a real dashboard `mission_event` (via `emit_dashboard_event`'s new `message_override` param, since this needs live data a static transition-message dict can't hold).
- **Pet "rescued"**: `sim.pet_rescued` flips `True` the instant REPORTING ends. `run_live` watches it (edge-triggered, `pet_hidden` flag) and relocates the pet model off-map (`PET_HIDDEN_POS`, reusing `set_pet_pose` rather than fiddling with mesh alpha/visibility, which is more fragile across renderers). R-reset brings it back automatically, since reset already respawns the pet via a fresh `PetWanderer` at `INITIAL_PET_POS`.
- **RETURNING**: new `_step_returning()` plans a path home via the same `plan_path` A* as everywhere else, **deliberately not reusing `start_return_home()`/`manual_return_active`** (the manual RETURN_HOME mechanic) -- that one intentionally bypasses FSM state so the dashboard button can interrupt from any mission phase, but this auto-return *is* the mission's real final phase and should genuinely show RETURNING on the dashboard, not whatever state was active before. Reaching home sets `sim.done = True`, matching RETURNING being terminal in `mission_fsm.py`.
- **Bug found and fixed via live testing**: a full lawnmower sweep completing without ever finding the pet left the rover idling forever at the sweep's last waypoint -- no give-up/re-search behavior had ever been defined (a known, deliberate gap flagged early in the project). Since the pet wanders on its own, `_plan_next_search_leg` now loops back to the start of the pattern instead once exhausted, rather than idling -- bounded by a generous attempt cap as a safety net against spinning forever recomputing failed A* plans if the rover were ever truly boxed in (not expected in practice, but a bare `while True` inside one `step()` call would hang the whole real-time sim if it ever happened). Confirmed live: "yes it was perfect."
- Verified: full sequence traced directly (correct state order and timing -- 9.9s delivery, exactly 5.0s reporting), headless regression now completes the entire mission end-to-end (previously stopped at COMFORTING), re-sweep confirmed via direct test (5 full passes over 400s, never hit the safety fallback), full 61/61 suite passing, confirmed working live by you twice (once before the re-sweep fix surfaced the gap, once after).

### Status text removed from the live PyBullet window (done, later session still, **not committed as of this note**)

The always-on-screen status text (`_status_label`/`STATUS_TEXT_POS`, e.g. "AUTONOMOUSLY SEARCHING...", "MISSION COMPLETE...") was removed entirely at your request ("remove the big flashing message") -- it was being deleted and recreated via `p.removeUserDebugItem`/`p.addUserDebugText` every single frame, which visibly flickered and was distracting for the photos/video you were taking for the presentation. `_status_label()` itself and the now-unused `STATUS_TEXT_POS` constant were deleted too (nothing else referenced them). `FAIL_MESSAGE_POS`/the red SPACE-failed message are untouched, separate feature. Verified: headless regression still passes, confirmed no other code referenced the removed names.

### `--live` now has a hard runtime dependency on `torch`/`ultralytics`/`websocket-client`

Being installed in whatever env runs it (for the dashboard-bridge/detection-adjacent imports), where it previously only needed pybullet/opencv/numpy/pillow. Not an issue in `paws_sim3d` (already has everything), but worth knowing if `--live` is ever run in a different/fresh env.

### What's left, explicitly deferred until after MDR (your call)

- **Mission-input form** (photo + last known location + search area, submitted through the dashboard) — doesn't exist on either side yet, needs a conversation with Samantha. Moved to stretch goal, not an MDR target.
- **ROS1/2 integration** — you want the code written and "kept ready," but confirmed **not** an MDR goal after all (earlier in this project it had briefly been flagged as MDR-required; that's now superseded by this instruction). Not started. Do this after MDR, not before.
- **Detection without the dashboard running** — found live during MDR prep: with no dashboard connected, the sim has no path to get camera frames to the detection worker (frames are relayed sim → dashboard → detection worker, and results come back the same way), so YOLO auto-trigger silently does nothing and the rover just drives through the pet — SPACE still works as a manual trigger in this case, so it's not a demo blocker, just a real architectural dependency worth removing. **Fixed for real hardware** (see below) — `detection_worker.py` now supports `--camera-index` to read frames directly from a local camera, no dashboard required. The sim's own frame source is unaffected (still relays through the dashboard, since that's the only way it can produce frames at all).

### Hardware deployment: placeholder glue scripts (earlier this session)

Started filling in the three real gaps identified when planning the Pi 5 deploy (see `HARDWARE_DEPLOYMENT.md`, with the actual `git clone` → venv → `pytest` → dashboard/detection Pi setup commands). All placeholders with fake I/O — see the next section for what replaced this once real hardware specs came in from the two hardware engineers the same night.

### Hardware deployment: real ESP32-hub implementation (later, same session)

The hardware engineers sent back actual wiring, and it changed the design, not just filled in blanks — recorded here so the reasoning isn't lost:

- **GPS and the IMU are wired to the ESP32, not the Pi** — the ESP32 is the hub for every sensor/actuator (GPS, IMU, ESC, steering servo), talking to the Pi over one USB serial link. This is a fundamentally different shape than the original plan (GPS on the Pi's own UART, IMU on the Pi's own I2C).
- **The rover is throttle + steering (Ackermann), not differential left/right wheels** — one drive motor (a Hobbywing QuicRun 1060 ESC) and one steering servo. `compute_motor_commands()` (left/right) doesn't apply.
- **The IMU (Adafruit BMI270) is accel+gyro only, no magnetometer** — so there is no sensor giving an absolute compass heading. Resolved by computing heading from consecutive GPS fixes (course-over-ground) instead, which only works once the rover has moved a meaningful distance.

What got built in response, all real code now (not placeholders):

- **`esp32_firmware/paws_rover_firmware/paws_rover_firmware.ino`** (new) — ESP32 firmware: reads GPS (GPIO16/17, 9600 baud) and the BMI270 (I2C, GPIO21/22, best-effort), drives the ESC (GPIO18) and steering servo (GPIO19) via RC PWM, relays GPS/IMU to the Pi and receives throttle/steering commands from it, with a 1-second command-timeout failsafe. **Not yet flashed or bench-tested** — the ESC neutral-throttle point and steering sign are both explicitly unverified, see `esp32_firmware/PROTOCOL.md`'s "Known unverified assumptions."
- **`esp32_firmware/PROTOCOL.md`** (new) — the Pi↔ESP32 serial protocol both the firmware and the Python code implement: `GPS,<lat>,<lon>` / `IMU,...` from the ESP32, `CMD,<throttle>,<steering_deg>` from the Pi, 115200 baud (our own choice, not something measured).
- **`nav/paws_nav/heading_controller.py`** (modified) — added `compute_ackermann_command()` alongside the original `compute_motor_commands()` (kept, unused for now but harmless). New function outputs `(throttle, steering_deg)` for the actual rover's actuator shape. 5 new tests added in `nav/tests/test_heading_controller.py`, full suite (66 tests) passing.
- **`nav/scripts/esp32_link.py`** (new) — owns the one shared serial connection to the ESP32 (`/dev/ttyUSB0` @ 115200, port **not yet confirmed** against the real hardware) so `gps_feed.py` and `motor_driver.py` aren't fighting over the same port; background thread parses incoming `GPS`/`IMU` lines into shared state.
- **`nav/scripts/gps_feed.py`** (rewritten) — `read_gps_fix()` now reads the real ESP32 link (returns `None` if no fix yet, no more fake fallback data). `read_compass_heading_deg()` computes course-over-ground from consecutive fixes, returns `None` if there hasn't been enough movement yet.
- **`nav/scripts/motor_driver.py`** (rewritten) — `send_motor_command(throttle, steering_deg)` (new signature, was `left_cmd, right_cmd`), sends a real `CMD` line over the ESP32 link. Bench self-test included (`python motor_driver.py`) — must be run with wheels off the ground first.
- **`nav/scripts/heading_bridge.py`** (rewritten) — uses `compute_ackermann_command()` instead of the differential-drive controller, and holds the rover still (`throttle=0`) whenever `gps_feed` returns `None` for the fix or heading, instead of crashing on missing data.
- **`nav/scripts/detection_worker.py`** (modified again) — `--camera-index` (USB webcam) kept as a dev-machine-only fallback; added `--picamera`, the real path for the confirmed hardware (Pi Camera Module 3 over CSI, via `picamera2`). Needs `sudo apt install python3-picamera2` on the Pi (system package, not pip) — `HARDWARE_DEPLOYMENT.md` section 1.7 covers this, including the venv needing `--system-site-packages` to see it.
- **`nav/requirements.txt`** — added `pyserial`.

**Still explicitly not done / not yet verified** (see `HARDWARE_DEPLOYMENT.md` section 6 for the full current list): ESC neutral-point and steering-sign bench checks, GPS baud rate confirmation against the real NEO-6M, camera FPS benchmark at the real operating resolution, the real obstacle survey, and real-time obstacle sensing (still correctly out of scope for the pre-surveyed-map demo).

### Found and fixed a real deadlock in `heading_bridge.py` (same night, before any hardware test)

Caught this reviewing the chain end-to-end, not from a live test: heading only becomes known once the rover has moved (course-over-ground, no magnetometer), but the loop held `throttle=0` whenever heading was unknown — meaning it would never move at all, since moving is the only way heading is ever established. Fixed by driving straight and slow ("bootstrapping") whenever a GPS fix exists but heading doesn't yet, switching to normal closed-loop steering the moment a heading estimate becomes available. Committed as `c74f18a`.

### `box_test.py` (new) — open-loop test, no GPS, for tonight specifically

You asked for a way to test indoors before GPS is in play: drive straight, curve left, repeat — tracing a box (rounded, not sharp-cornered, since this is Ackermann/car-style steering and can't pivot in place). Sends timed throttle/steering commands directly to the ESP32 via `motor_driver.py`, nothing GPS/heading related at all. `TURN_DURATION_S` is an explicit untuned guess (how long a curve takes to come around ~90° depends on speed/wheelbase, neither characterized yet) — meant to be adjusted by eye after watching the first run.

**Recommended order for tonight, added to `HARDWARE_DEPLOYMENT.md`**: (1) `motor_driver.py`'s bench self-test, wheels off the ground, to check the ESC neutral point and steering sign — both still unverified; (2) `box_test.py` to confirm the rover actually drives a sensible pattern indoors; (3) only then `heading_bridge.py` outdoors with real GPS. Not yet committed as of this note.

**Update (a few days later):** the bench check and `box_test.py` both worked on the real rover — it drives the open-loop circuit automatically, so the ESC neutral point and steering sign held up. GPS-driven navigation (`heading_bridge.py`) and everything below are still untested on hardware.

### Planned next: camera/dog detection tests, obstacle avoidance (design only, nothing built yet)

Decisions and findings from planning, recorded so they survive this chat:

- **The "20-30 FPS" figure is the camera feed on the team's interface (capture + encode + network), not YOLO.** Real inference speed on the Pi is still unmeasured. `detection_worker.py` runs plain PyTorch on the CPU (not the Hailo HAT) and is hard-coded to 1 thread (`torch.set_num_threads(1)`, a Mac-only workaround). `CAMERA_DETECTION_TESTS.md` (new) has the step-by-step tests for the engineer: camera ownership, an inference benchmark (1 vs 4 threads, 640 vs 960 input, stream on/off), a live sanity check, a dog range test at 1.5-10 m, and an optional detection-while-driving test.
- **Open integration question: who owns the camera.** Only one process can open the Pi camera at a time, so the team's interface (not in this repo, nothing new on `origin/main`) and `detection_worker.py --picamera` can't both run. Test 0 settles it. Preferred end state: the detector owns the camera and publishes frames to the interface, so the UI is out of the robot's control path.
- **Obstacle detection does not exist yet in any form** (A* uses a hand-typed list; the dashboard's "Ultrasonic" card is `random.uniform(0.3, 2.0)` in `app.py`). The pre-surveyed-map approach is also fundamentally limited by GPS accuracy (a NEO-6M is ~2.5 m at best vs the 1.0 m obstacle margin), which is the real argument for live sensing.
- **Planned design (not started):** three layers — an ESP32 ultrasonic STOP/SLOW reflex (new `US,`/`SAFE,` protocol lines; reflex stays on the ESP32 because the Pi loop is only 2-5 Hz); Pi-side perception fusion (camera + ultrasonic, with the pet separated from obstacles by comparing the ultrasonic range in the pet's bearing sector against the camera's estimated pet range); and a local avoidance planner in `paws_nav/obstacle_avoidance.py` that picks among precomputed steering arcs (the rover can't pivot), with a "VFH-lite" 3-sector variant. Compute plan: one shared YOLO pass for dog + COCO obstacle classes (COCO has person/chair/bench/potted plant but not trees/rocks/bushes), no second CNN on the CPU, dashboard on a laptop rather than the Pi, detections sent to the nav loop over a local channel rather than the dashboard's Socket.IO relay. Needs from the team before building: sensor model/count/mounting, measured rover speed and turning radius, which obstacles matter for the demo, whether the Hailo HAT is installed.
- **Longer circuit:** `nav/scripts/lawnmower_circuit.py` (new, not yet committed or run on the rover) is an open-loop lawnmower-*looking* path: N straight strips joined by U-turns that alternate left/right, each U-turn being two full-lock quarter-turns with an optional straight between them (`--spacing-s`). Same style as `box_test.py`; `--dry-run` prints the plan without touching the ESP32. It is not the search algorithm: nothing on this branch drives `paws_nav/lawnmower.py` on the real rover (that needs GPS or another way to follow a path, plus turn-radius-aware spacing). All timings (`--turn-s` etc.) are untuned guesses; the tuned `box_test.py` values were never committed. Still open: the real turning radius and speed, and the available test space.

### Camera obstacle avoidance demo (built for a same-day demo, not yet run on the rover)

Built after the team asked to demo pet + obstacle detection on the rover and steer away from obstacles using the camera alone (ultrasonic still in the works). Uses the existing COCO `yolov8n.pt`: it already knows chair, couch, bench, dining table, potted plant, person and more, but has no cone class (cones were dropped from the demo). `detection_worker.py` discards everything except dog/cat, so this is a separate script rather than a change to it.

- **`nav/paws_nav/obstacle_avoidance.py`** (new, pure Python, 16 tests in `tests/test_obstacle_avoidance.py`, full suite 82 passing): bounding box → bearing + a "closeness" proxy (bottom edge of the box / frame height, no camera calibration), then `ObstacleAvoider` picks the nearest clear heading and steers toward it, slows while swerving, holds the swerve ~0.8 s after the obstacle leaves the frame, and STOPs if a very close obstacle is in the straight path or no gap exists (the rover can't pivot or reverse). Thresholds depend on camera mounting and **must be tuned on the rover**.
- **`nav/scripts/obstacle_demo.py`** (new): one process owns the camera (so the team's interface must be stopped), one YOLO pass per frame, pets vs obstacles split by class, a pet that gets close makes the rover stop and hold, live annotated MJPEG view on port 8081 with the avoid/stop lines drawn on it. **Defaults to a dry run; `--drive` is needed to send any motor command**, with a 3 s countdown, a `--max-seconds` cut-off, and stop on any exception. Verified here only on sample images (`--image`) and the stream server; the picamera2 capture path and driving have not run on hardware.
- **Blind spots:** it cannot see anything outside the obstacle class list (walls, boxes, cones, trees). Demo with furniture and people.
- **`nav/OBSTACLE_DEMO.md`** (new): dry run → tune the two closeness lines → drive.
- **Fixed a probable colour bug in `detection_worker.py`:** picamera2's `"RGB888"` format is B,G,R-ordered, so the worker's extra RGB→BGR flip was handing YOLO red/blue-swapped frames. Now returns the array as-is. Unverified on the Pi; the demo's live view (`--swap-rb` flag) is the visual check, and if it shows swapped colours the worker needs flipping back.
- Also: `motor_driver.send_motor_command` gained `verbose=True`; the demo passes False. Detection speed is still unmeasured on the Pi (`CAMERA_DETECTION_TESTS.md` Test 1), and the loop rate equals the detection rate.

## Git workflow (read this first when resuming)

`main` is kept demo-ready at all times — a teammate also pushes to it directly, and it should always reflect a working, presentable state. New feature work happens on branches, merged back once verified. Check `git branch --show-current` on resume; don't assume you're on `main`.

**Currently active: `feature/manual-movement-and-maneuvering`** — created off `feature/dashboard-sim_integration`'s tip to hold everything built for MDR. Per your explicit instruction, this is the MDR-ready checkpoint branch, **pushed to origin**; `feature/dashboard-sim_integration` remains **the base branch for all future work** going forward (e.g. ROS1/2, the mission-input form, after MDR) — don't assume either branch name from memory, check `git branch --show-current` on resume.

Two commits on it so far, both pushed:
- `b63e6b8` — dashboard integration + manual override + camera-based maneuvering (everything through the first live-testing pass)
- `6c36546` — after-finding process (comfort/deliver/report/return) + the search re-sweep fix

**Uncommitted as of this note**: the status-text removal (see "Status text removed..." section above) — `nav/scripts/simulate_pet_rescue.py` has changes on disk not yet committed. Check `git status` on resume; don't assume everything described in this file is committed.

How the branches before this one came to be, so the topology doesn't get re-derived wrong later: your teammate Samantha independently built `paws-dashboard/` (a Flask + Flask-SocketIO operator dashboard) on her own branch `samantha-dashboard`, based off an older commit (`60c006b`, before autonomous-search/satellite-view/pet-wandering existed) — so it only ever touched files under `paws-dashboard/`, never `nav/`. `feature/dashboard-sim_integration` was created off `feature/satellite-view`'s tip (`b9af7ea` — autonomous-search + satellite-view + pet-wandering, all of it) and then merged with `samantha-dashboard`. Since the two branches never touched the same files, the merge was clean, no conflicts. `feature/autonomous-search`, `feature/satellite-view`, and `samantha-dashboard` are all kept around as rollback points if something goes wrong — not deleted, just superseded as the active line of work.

**What's in the tree as of `feature/manual-movement-and-maneuvering`**: everything through the after-finding process and search re-sweep — see the "Dashboard + detection integration" section above and its subsections for the full technical detail. MDR-ready as of this note; you're currently taking screenshots/recording video of it for the presentation.

## Picking this back up (most recent session)

Working on the MDR priority list (bigger environment / autonomous search / satellite view / pet wandering / mission input, roughly in that order — see the priority chart discussed earlier in this project). Prior session (now committed as `37dc2c5`) built **autonomous search**:

- **Autonomous lawnmower search**: `PetRescueSim` now generates a `lawnmower.py` coverage path on init and drives it leg-by-leg (each leg routed around obstacles via `plan_path`) instead of idling until SPACE. SPACE still works exactly as before — it interrupts the search from wherever the rover currently is and reroutes straight to the pet. Refactored `step()`/`_advance_along_path()` so search-leg-following and pet-approach share the same (already-debugged) waypoint logic.
- **Environment**: `BOUNDS` (legal-movement world, what A* and pet-dragging respect) is back to the original 80×60m per your explicit request. A new, smaller `SEARCH_AREA_BOUNDS` (40×30m) is what the obstacle field and the autonomous sweep are actually confined to — same compact, dense forest as before, just now sitting inside the bigger world instead of being the whole world. `ROVER_START` moved to near a `SEARCH_AREA_BOUNDS` corner so the first sweep leg is only a few meters, per your request, and a visible base marker (yellow pad + pole + flag) now sits at `ROVER_START`.
- **Bug fixed — infinite loop on a short segment**: A*'s path can end with a very short final corrective segment (seen as low as ~0.57m) requiring a sharp turn the rover's turning radius can't complete at speed, so it circled the waypoint forever instead of ever crossing past it. Fixed with `_drop_short_segments()`, applied to every planned path (search legs and pet-approach both) — merges away any segment shorter than `MIN_LEG_LENGTH_M` (1.5m), always keeping the true start/goal.
- **Diagnostics**: SPACE-press handling now prints to the terminal in every case (success, unreachable-pet failure, or pressed-while-not-SEARCHING) — previously failures were silent to stdout and only shown as on-screen text in the PyBullet window, which made remote debugging impossible.

A later session built the **satellite/GPS overhead view** on a new `feature/satellite-view` branch (branched off `feature/autonomous-search`'s tip) — see the "Update: satellite/GPS overhead view" note above. Short version: a third live `cv2` window, fixed over the whole `BOUNDS` area (doesn't track the rover, by your choice), rendering the real scene top-down rather than a schematic map; trail markers extended to drop during the SEARCHING sweep (yellow) too, not just the APPROACHING leg (blue, unchanged), so the view actually shows sweep coverage. You ran it live yourself and found two bugs (PyBullet's built-in preview panel flickering between the onboard/satellite feeds; the dog essentially invisible from directly overhead) — both fixed and reconfirmed by you live. Committed (`bc9d3ea`, `291240c`) and pushed to `origin/feature/satellite-view`.

A later session built **pet wandering** on top of that, still on `feature/satellite-view` — see the "Update: pet wandering" note above for the full detail. Short version: a new `PetWanderer` class drives the pet around `SEARCH_AREA_BOUNDS` on its own, obstacle-routed via the same A* the rover uses, with arrow keys kept as a manual override per your choice. Verified via direct headless smoke tests (5 trials, consistent ~1.1 m/s pace, obstacle clearance always positive, always in-bounds) plus the full test suite and a headless `--save` run, then confirmed working live by you. Committed (`b9af7ea`) and pushed to `origin/feature/satellite-view`.

A later session started with a design question you raised after watching the search live: the rover drove right past the pet without stopping, which was expected at the time (SPACE was still the only detection trigger) — this led into confirming the intended future architecture (real detection auto-firing the same interrupt-and-approach path SPACE already exercises, no changes needed to the interrupt machinery itself). That session then expanded scope significantly: you identified two new MDR requirements — operator dashboard telemetry/mission-input (Samantha's website) and ROS1 integration being required before MDR, not just eventually — and had me pull Samantha's branch to read her actual code rather than guess at the interface. `feature/dashboard-sim_integration` was created off `feature/satellite-view`'s tip and merged with `samantha-dashboard` (clean, no conflicts) as **the base branch for all future work**; `feature/autonomous-search`, `feature/satellite-view`, and `samantha-dashboard` were kept as rollback points.

**This session (the marathon one, presenting tonight)** is where the actual dashboard wiring happened — see the **"Dashboard + detection integration"** section above for the full detail, this is just the narrative. Roughly in order:

1. Broke down what Samantha's dashboard actually has (components, real vs. placeholder data) and confirmed it runs on this machine (after fixing a port 5000/AirPlay Receiver conflict).
2. Built the core telemetry bridge (GPS/path, mission state/events, speed) — sim as a Socket.IO client, dashboard relaying to browsers.
3. You caught two real bugs live: the rover passing right by a visibly-nearby pet without SPACE working (root cause: `PetWanderer`'s obstacle clearance didn't match the rover's own path-planning clearance — fixed), and an ugly satellite-view panel you had me add to the dashboard then explicitly asked to remove (reverted cleanly).
4. Swapped the camera feed to the sim's onboard render, added the distance-to-pet field.
5. Wired real YOLO detection — this took most of the session's remaining time, chasing a segfault through three different process architectures before finding the actual root cause (`cv2`'s JPEG codec conflicting with `torch` in the same process, regardless of threading) and the fix (decode with Pillow instead of cv2, keep detection in its own process as insurance). Full story preserved in `detection_worker.py`'s docstring and the checkpoint section above — don't let this get re-derived from scratch if it comes up again.
6. Wired the auto-trigger (detection → interrupt search → approach, no SPACE needed), then retuned its thresholds twice against real observed failures during live testing, ending at "1 confident detection" rather than a streak (see "Auto-trigger threshold tuning" above for why streaks didn't work here).
7. Built `run_demo.sh` — one command, three processes, right order, opens the browser automatically.

**What SPACE does now, for anyone picking this up cold**: it's still there as a manual backup, but it is **no longer the only trigger** — real YOLO detection on the rover's actual onboard camera feed auto-fires the same path. This is a change from every earlier note in this file that described SPACE as the sole detection mechanism; that's now specifically false.

**A later session (after live-testing the dashboard integration end to end and confirming it worked)** built the two pieces flagged as remaining above, wrapping up everything targeted for MDR:

- **Manual override + RETURN_HOME** — see the dedicated section above. Live-testing caught a real UX problem (LEFT/RIGHT spinning forever instead of a bounded turn) and a real bug (RETURN_HOME circling forever short of home, a pre-existing latent issue in `_advance_along_path` that nothing before this had ever exercised) — both fixed and reconfirmed live by you.
- **Camera-based maneuvering** — see the dedicated section above. The approach now steers off the live detection's bounding box via `visual_servo.compute_target_bearing` (a module written months ago that had never actually been wired in until now), falling back to A* path-following when the pet isn't visible. Confirmed working live by you, who then asked what it actually buys us: real vision-guided steering instead of omniscient-coordinate navigation, satisfying the MDR requirement and being logic that transfers directly to real hardware.

You then said to stop testing and move to presentation prep: mission-input form and ROS1/2 integration are both explicitly deferred to after MDR (ROS1/2's code should still get written and kept ready, per your instruction, just not before MDR) — see "What's left, explicitly deferred until after MDR" above. `feature/manual-movement-and-maneuvering` was created off `feature/dashboard-sim_integration`'s tip to hold everything as the MDR-ready checkpoint. Committed and pushed as `b63e6b8` ("Wire dashboard integration, manual override, and camera-based maneuvering").

**A later session (still presentation prep, not testing/building new integration surface)** covered the software block diagram and the after-finding process:

- You shared a PDR-era software block diagram image and asked what needs updating on your (navigation) side only, plus two teammate-flagged changes (GPS module now the NEO-6M; food dispenser now a water dispenser with a submersible motor, exact part TBD). You gave an explicit constraint that mattered: don't touch anything not yet implemented, leave those as future/aspirational exactly as they were. I gave you a ChatGPT prompt to regenerate the diagram; you brought back the regenerated version and I reviewed it. One discrepancy I flagged (not fixed, just noted): the Manual Override Controller was routed through Data Logging instead of straight to the Operator Device. No action was requested on this beyond flagging it — pick it up if it still matters for your slides.
- **After-finding process (approach → feed → report → return)**: your teammates advised building this next, so we implemented it end-to-end in `simulate_pet_rescue.py`, driving the previously-unused COMFORTING/DELIVERING/REPORTING/RETURNING states in `mission_fsm.py` for the first time. Flow: TARGET_REACHED fires instantly on approach (no more `self.done=True` short-circuit) → COMFORTING is an instant pass-through that picks a random 7–10s delivery duration and fires COMFORT_COMPLETE → DELIVERING holds for that randomized duration, showing a feeding/delivery message, then builds a report message with the pet's real lat/lon (via `enu_to_latlon`) and fires DELIVERY_COMPLETE → REPORTING displays that report to the operator for 5s, then hides the pet marker and fires REPORT_SENT → a new `_step_returning()` (deliberately separate from the manual `start_return_home()`/`manual_return_active` path, so the FSM genuinely shows RETURNING rather than faking it) plans an A* path home and drives it, setting `self.done=True` on arrival, with a "mission complete" message. See the dedicated after-finding section above (added this session) for full implementation detail.
  - **Live-tested bug found and fixed**: you reported "the rover didnt find the pet for a while, but it did exhaust through the entire lawnmower sim and stopped completely" at the top-left of the environment. Root cause: `_plan_next_search_leg()` used to set a permanent `search_exhausted=True` flag once every leg was tried, so the rover just idled forever if the pet wasn't found on the first full sweep. Per your choice on the follow-up question, fixed by looping the sweep instead: the leg index resets to 0 and the rover re-sweeps the search area again, with a bounded-loop safety fallback kept in case something else goes wrong. Confirmed by you ("yes it was perfect") on the next live run.
  - Committed and pushed as `6c36546` on `feature/manual-movement-and-maneuvering`.
- You then took screenshots/recorded video of the live sim for the presentation, relaunching the demo stack a few times along the way. During this you asked to remove "the big flashing message" — the on-screen PyBullet status text (`_status_label()`, updated every frame, covering cases like MANUAL OVERRIDE/RETURNING HOME/SEARCH EXHAUSTED/REPORTING/etc.) — because it was visibly flickering in the recordings. That function, both of its call sites, and the now-unused `STATUS_TEXT_POS` constant were deleted entirely (confirmed via grep, zero remaining references). **This change is made on disk but not yet committed** — `git status` will show `simulate_pet_rescue.py` as modified; commit it (with a message like "Remove flickering on-screen status text from live PyBullet window") before doing anything else that touches this file, so it doesn't get tangled up with unrelated changes.
- You also asked for a plain summary of the software/tech stack used, for your own presentation-prep purposes — no code changes came out of that, just talking points delivered directly in chat.
- Most recently, you asked to run the full demo stack once more end-to-end ("run the latest bit of code to test out the new mission end to end") before deciding the chat needed to be handed off due to context length.

**What's actually next**: nothing new to build for MDR — everything targeted for it (search, satellite view, pet wandering, dashboard integration, real detection, manual override, camera-based maneuvering, after-finding process, re-sweep fix) is done and has been live-tested successfully at least once. The concrete next steps are: (1) commit the uncommitted status-text removal, (2) presentation prep (slides, the block-diagram update, more screenshots/video as needed) — no further code work expected there, (3) post-MDR only: build the mission-input form (needs a conversation with Samantha about her dashboard's interface) and write the ROS1/2 integration code (keep it ready, not MDR-blocking).

**Check `git status`/`git log` on resume** for the actual current commit state — this file describes intent as of when it was last edited, not a live view.

Everything in the "Where we are in the build order" section above (modules 1–5) is committed and pushed to https://github.com/Mukund1608/PAWS_Rover (`main` branch). Everything in the "Demo track" section is progressively committed on feature branches, currently `feature/manual-movement-and-maneuvering` (commits `b63e6b8`, `6c36546`, plus one uncommitted change described above) — check `git log` and `git branch` on resume rather than assuming from this file alone, since branch state changes faster than this doc does.
