# PAWS Nav Stack — Progress Checkpoint

Last updated: 2026-07-29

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
3. Detection is driven by an actual (simulated) detection pipeline + camera — not an instant "here are the exact coordinates" handoff. The camera is used both to detect the animal and to maneuver toward it once detected (i.e., real vision-based steering, likely VFH, not a straight line to known coordinates).
4. Once found: the "after finding" process (approach, feed, report, return) — user has explicitly deferred designing this in detail for now ("let's do the after finding process after, obviously"), so it's acknowledged as required but not yet scoped.

**Other required changes from the current demo:**
- ~~Larger environment than the current 32×20m~~ — **done**, see the autonomous-search session's environment rework (`BOUNDS` now 80×60m).
- ~~Both the rover and the pet move around the environment~~ — **done**, see the pet-wandering session note.
- ~~A satellite/GPS-style overhead view of the mission~~ — **done**, see the satellite-view session note.
- ~~Integration with an existing "automation and mapping pipeline"~~ — **resolved, was a wording mix-up**: this referred to the current demo's own search→detect→approach flow (already built), not a separate external system. No unknown integration surface here after all.
- **A teammate is separately building a real, picture-based detection pipeline** that will eventually plug into this codebase's movement/navigation logic. Not built yet, not this codebase's responsibility to build — but the navigation code should expose a clean interface for it to plug into later (see plan below). **As of this note, you haven't yet made contact with this teammate about it** — worth doing soon, since the whole "swappable interface" plan depends on knowing the real pipeline's actual input/output shape eventually.
- **Operator dashboard integration (new, added this session; merged with mission input)**: a different teammate (Samantha) built a website that acts as an operator's dashboard — now merged into this codebase as `paws-dashboard/` on `feature/dashboard-sim_integration` (see the Git workflow section). It's treated as a **bidirectional** integration, not just telemetry output. Her code was read directly, so the interface question is now partially answered rather than fully unknown:
  - **Protocol is known**: Flask + Flask-SocketIO (WebSocket events), not a file or REST API. `app.py` emits `detection_update`, `gps_update`, `telemetry_update`, `mission_update`, `mission_event`, and listens for `manual_command` (FORWARD/BACKWARD/LEFT/RIGHT/STOP/RETURN_HOME/EMERGENCY_STOP).
  - **Currently fully self-contained, not connected to our sim at all**: it uses the laptop's own webcam + a bundled YOLOv8n model (`yolov8n.pt`) for real dog/cat detection, and a `simulated_rover_worker` function generates **all** telemetry (GPS, battery, speed, signal, temperature, water level, "distress score," "fusion confidence") from `random.uniform`/`random.randint` calls — explicitly commented by Samantha as "replace this worker with real GPS and sensor code when the Raspberry Pi becomes available."
  - **Out (dashboard shows)**: confidence rating already exists (`detection.confidence` from YOLO, `telemetry.fusion_confidence`). **Distance to the pet and path taken do not exist anywhere** — checked both `app.py`'s emitted fields and `static/script.js`'s listeners, neither is present. These need to be added to both the emit side and (for path taken, at least) some client-side display, which is Samantha's code to change, not just ours.
  - **In (dashboard drives)**: the mission-input workflow's three inputs (photo, last known location, search area) are still assumed to be *submitted through this dashboard*, but there's currently no form/route in her code for that at all — it doesn't exist yet on either side.
  - **Two real integration options for the detection side**, worth deciding between rather than assuming: (a) replace her webcam+YOLO capture with our simulated detection (ground-truth pet position projected into the onboard camera view), or (b) literally feed our PyBullet onboard-camera frames into her *existing* YOLO pipeline instead of a real webcam — genuinely viable since it's already a working dog/cat detector, would need no model changes.
  - **Still needs a conversation with Samantha** before real wiring starts — this is her running code, and the specific gaps above (distance/path fields, mission-input form, which detection option) all involve decisions on her side of the app too, not just ours.
- **ROS1 integration must be complete before the MDR presentation**, confirmed by the user this session — not just an eventual "someday" item. Per the project's build order at the top of this file, nothing has been wrapped in a ROS1 node yet; all of `paws_nav/` is still pure Python core logic with ROS glue deliberately deferred throughout. This is a substantial chunk of remaining work that hadn't been on the MDR-specific radar until now.

**Explicit long-term intent, stated by the user:** the simulation should be built so that once it's all working correctly, it can be connected to the *actual* rover fairly easily once that's fully built — i.e., the sim isn't just a presentation prop, it's meant to validate logic that transfers to real hardware. This matches the project's existing "pure Python core logic first, hardware/ROS glue deferred" philosophy — the answer is to keep detection/steering/mission logic in plain Python modules (like the rest of `paws_nav/`) that don't know or care whether their inputs come from PyBullet's simulated camera or a real Pi Camera + Hailo accelerator, so swapping the input source later doesn't require rewriting the logic itself.

**Is PyBullet still the right tool for this?** Yes, no reason to switch: it's already free/cross-platform, capable of physics + camera rendering (used for both the onboard and this week's planned satellite view), and — critically — none of the actual navigation/detection/mission logic needs to know it's running inside PyBullet at all, since that logic lives in plain Python modules (`mission_fsm.py`, `path_planning.py`, `heading_controller.py`, `visual_servo.py`, and whatever detection module gets built) that PyBullet just calls into. That separation is exactly what makes the "connect to the real rover later" goal achievable — the simulation is a swappable front-end, not something the core logic is welded to.

**Honest gap assessment against this target, as of this note:**
| Requirement | Status | Rough effort |
|---|---|---|
| Larger environment | **Done** | — |
| Rover moves autonomously (no keypress trigger) | **Done** — autonomous lawnmower sweep, obstacle-routed leg by leg, SPACE still interrupts to the pet | — |
| Pet moves autonomously | **Done** (`--live` only — see "Update: pet wandering" note below) | — |
| Real (simulated) detection pipeline + camera-based maneuvering | Not started | High — the core missing piece; needs simulated bounding boxes, a confidence-fusion model, and VFH-based steering |
| Satellite/GPS overhead view | **Done**, confirmed working in `--live` | — |
| Integration with the existing automation/mapping pipeline | Resolved — was a wording mix-up, no real integration surface (see bullet above) | — |
| After-finding process (feed, report, return) | Explicitly deferred by the user | Not estimated yet |
| **Dashboard integration** (merged: mission input **+** operator dashboard telemetry) — mission input (photo, last known location, search area) submitted *through* the dashboard; telemetry (distance to pet, path taken, confidence rating) shown back on it | `paws-dashboard/` merged into the tree; protocol (SocketIO) now known; **not yet wired to our sim** — still self-contained on webcam+YOLO+random telemetry | Medium — protocol known, but distance/path fields and the mission-input form don't exist on Samantha's side yet, and still needs a conversation with her |
| **ROS1 integration** (new — confirmed required before MDR, not just eventually) | Not started — nothing in `paws_nav/` has been wrapped in a ROS1 node yet | High — this is the whole "hardware glue" layer for every module built so far |

Bottom line: the current demo is a reasonable foundation (FSM, path planning, heading control, environment/camera rendering are all real and reusable) but two things now stand out as the actual long poles before MDR: the detection-driven autonomous search (still not started) and ROS1 integration (also not started, and newly confirmed as MDR-required rather than a someday item).

### Build plan for detection: simulated now, swappable for the real thing later

Since a teammate's real (picture-based) detection pipeline is coming but isn't ready yet, the plan is to build a **simulated stand-in with the exact same interface shape** the real one will eventually use, so swapping one for the other later doesn't touch the navigation/steering code at all:

1. Define (or reuse/extend) a clean detector boundary: something like `detect_animals(camera_image) -> list[Detection]`, where `Detection` is the dataclass already defined in `visual_servo.py` (label, confidence, bounding box). The real pipeline just needs to conform to this same signature/return type when it's ready.
2. Build the simulated version now: derive fake-but-realistic bounding boxes + confidence scores from the simulation's own ground-truth object positions (projected into the onboard camera's view), instead of the demo's current instant "here are the exact coordinates" trigger.
3. Wire `visual_servo.py` / VFH steering to consume these `Detection` objects for real camera-based maneuvering, replacing the straight-line-to-known-coordinates approach used in last week's demo.
4. Everything downstream (FSM transitions, path planning, heading control) stays untouched — they already consume the confidence/target abstraction, not raw sensor data.

This is the recommended first build target, since it's the piece everything else (autonomous search, satellite view context, MDR's core "how does the rover actually find the dog" story) depends on.

## Git workflow (read this first when resuming)

`main` is kept demo-ready at all times — a teammate also pushes to it directly, and it should always reflect a working, presentable state. New feature work happens on branches, merged back once verified. Check `git branch --show-current` on resume; don't assume you're on `main`.

**Currently active: `feature/dashboard-sim_integration`** — this is now **the base branch for all future work**, per your explicit instruction ("from now on we build from here"). Don't assume `feature/satellite-view` or `feature/autonomous-search` are current; check `git branch --show-current` on resume regardless of what this file says.

How this branch came to be, so the topology doesn't get re-derived wrong later: your teammate Samantha independently built `paws-dashboard/` (a Flask + Flask-SocketIO operator dashboard) on her own branch `samantha-dashboard`, based off an older commit (`60c006b`, before autonomous-search/satellite-view/pet-wandering existed) — so it only ever touched files under `paws-dashboard/`, never `nav/`. `feature/dashboard-sim_integration` was created off `feature/satellite-view`'s tip (`b9af7ea` — autonomous-search + satellite-view + pet-wandering, all of it) and then merged with `samantha-dashboard`. Since the two branches never touched the same files, the merge was clean, no conflicts. `feature/autonomous-search`, `feature/satellite-view`, and `samantha-dashboard` are all kept around as rollback points if something on the integration branch goes wrong — not deleted, just superseded as the active line of work.

**What's now in the tree**: everything under `nav/` (the full sim stack through pet-wandering) plus `paws-dashboard/` (Samantha's dashboard app), sitting side by side, **not yet wired together**. See "Dashboard integration: what Samantha's app actually expects" below for what was learned inspecting her code, ahead of actually connecting the two.

## Picking this back up (most recent session)

Working on the MDR priority list (bigger environment / autonomous search / satellite view / pet wandering / mission input, roughly in that order — see the priority chart discussed earlier in this project). Prior session (now committed as `37dc2c5`) built **autonomous search**:

- **Autonomous lawnmower search**: `PetRescueSim` now generates a `lawnmower.py` coverage path on init and drives it leg-by-leg (each leg routed around obstacles via `plan_path`) instead of idling until SPACE. SPACE still works exactly as before — it interrupts the search from wherever the rover currently is and reroutes straight to the pet. Refactored `step()`/`_advance_along_path()` so search-leg-following and pet-approach share the same (already-debugged) waypoint logic.
- **Environment**: `BOUNDS` (legal-movement world, what A* and pet-dragging respect) is back to the original 80×60m per your explicit request. A new, smaller `SEARCH_AREA_BOUNDS` (40×30m) is what the obstacle field and the autonomous sweep are actually confined to — same compact, dense forest as before, just now sitting inside the bigger world instead of being the whole world. `ROVER_START` moved to near a `SEARCH_AREA_BOUNDS` corner so the first sweep leg is only a few meters, per your request, and a visible base marker (yellow pad + pole + flag) now sits at `ROVER_START`.
- **Bug fixed — infinite loop on a short segment**: A*'s path can end with a very short final corrective segment (seen as low as ~0.57m) requiring a sharp turn the rover's turning radius can't complete at speed, so it circled the waypoint forever instead of ever crossing past it. Fixed with `_drop_short_segments()`, applied to every planned path (search legs and pet-approach both) — merges away any segment shorter than `MIN_LEG_LENGTH_M` (1.5m), always keeping the true start/goal.
- **Diagnostics**: SPACE-press handling now prints to the terminal in every case (success, unreachable-pet failure, or pressed-while-not-SEARCHING) — previously failures were silent to stdout and only shown as on-screen text in the PyBullet window, which made remote debugging impossible.

A later session built the **satellite/GPS overhead view** on a new `feature/satellite-view` branch (branched off `feature/autonomous-search`'s tip) — see the "Update: satellite/GPS overhead view" note above. Short version: a third live `cv2` window, fixed over the whole `BOUNDS` area (doesn't track the rover, by your choice), rendering the real scene top-down rather than a schematic map; trail markers extended to drop during the SEARCHING sweep (yellow) too, not just the APPROACHING leg (blue, unchanged), so the view actually shows sweep coverage. You ran it live yourself and found two bugs (PyBullet's built-in preview panel flickering between the onboard/satellite feeds; the dog essentially invisible from directly overhead) — both fixed and reconfirmed by you live. Committed (`bc9d3ea`, `291240c`) and pushed to `origin/feature/satellite-view`.

A later session built **pet wandering** on top of that, still on `feature/satellite-view` — see the "Update: pet wandering" note above for the full detail. Short version: a new `PetWanderer` class drives the pet around `SEARCH_AREA_BOUNDS` on its own, obstacle-routed via the same A* the rover uses, with arrow keys kept as a manual override per your choice. Verified via direct headless smoke tests (5 trials, consistent ~1.1 m/s pace, obstacle clearance always positive, always in-bounds) plus the full test suite and a headless `--save` run, then confirmed working live by you. Committed (`b9af7ea`) and pushed to `origin/feature/satellite-view`.

**This session** started with a design question you raised after watching the search live: the rover drove right past the pet without stopping, which is expected (SPACE is still the only detection trigger right now, see the note below) — this led into confirming the intended future architecture (simulated/real detection auto-firing the same interrupt-and-approach path SPACE already exercises, no changes needed to the interrupt machinery itself).

Then the scope expanded significantly: you identified two new MDR requirements not previously tracked — **operator dashboard telemetry/mission-input** (a teammate, Samantha, is building a website) and **ROS1 integration being required before MDR**, not just eventually. We agreed mission input and dashboard telemetry are really one bidirectional integration, not two separate items (see the merged "Dashboard integration" bullet above).

You then had me pull Samantha's branch (`samantha-dashboard`, pushed to origin, based on an older pre-autonomous-search commit) so I could read her actual code rather than guess at the interface — findings are in the "Dashboard integration" bullet above (Flask-SocketIO protocol, currently self-contained on a laptop webcam + YOLOv8n + fully randomized telemetry, distance/path fields don't exist yet, two viable options for wiring in detection).

Per your explicit instruction, `feature/dashboard-sim_integration` was then created off `feature/satellite-view`'s tip and merged with `samantha-dashboard` (clean merge, no conflicts, since Samantha's branch never touched `nav/`) — **this is now the base branch for all future work**. `feature/autonomous-search`, `feature/satellite-view`, and `samantha-dashboard` are kept as rollback points, not deleted, but nothing new should be built on them going forward. See the "Git workflow" section above for the full topology.

**What SPACE actually does, for anyone picking this up cold**: it hands the rover the pet's exact live coordinates directly — no sensor model, no estimation, zero uncertainty. This is still the same omniscient-knowledge placeholder flagged throughout this project; it is not simulating detection of any kind. That gap is exactly what the still-pending "detection pipeline" work (see the build plan above) is meant to close.

**This session also added two newly-identified MDR requirements** (not yet started, both documented in the gap table above): dashboard integration (mission input **and** telemetry, merged into one bidirectional item — both directions blocked on an interface conversation with the dashboard teammate that hasn't happened yet) and ROS1 integration, now confirmed as MDR-required rather than a someday item.

Next up is still genuinely open. Options on the table as of this note: start ROS1 integration (no external blocker, substantial known scope, and now confirmed MDR-required), continue the simulated-detection build plan (no external blocker either, see plan above), or start wiring `paws-dashboard/` to the sim now that its interface is concretely known — though full wiring still needs a conversation with Samantha for the pieces that touch her code (distance/path fields, the mission-input form, which detection option). The after-finding process remains explicitly deprioritized by you.

Everything in the "Where we are in the build order" section above (modules 1–5) is committed and pushed to https://github.com/Mukund1608/PAWS_Rover (`main` branch). Everything in the "Demo track" section is uncommitted-on-`main` but progressively committed on feature branches — check `git log` and `git branch` on resume rather than assuming from this file alone, since branch state changes faster than this doc does.
