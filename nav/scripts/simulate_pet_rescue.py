"""Interactive demo: a rover autonomously sweeps a large field scattered
with trees and rocks (lawnmower.py's boustrophedon pattern, each leg routed
around obstacles via path_planning.plan_path) until it "hears" a pet (you
press SPACE at any point to interrupt the search early), then plans the
best path to it and drives there. In --live mode, the pet wanders on its
own around the search area (also routed around obstacles via plan_path,
not a raw random walk) -- arrow keys override that and move it to wherever
you want instead, for as long as a key is held; the rover reads the pet's
current position at trigger time, so moving it (or just waiting for it to
wander) to different spots demonstrates the path planner adapting to
different cases in one session. Press R at any time to fully reset (rover,
pet, and mission state all back to their starting positions, including a
fresh search) without restarting the script.

The camera is keyboard-controlled (WASD to orbit/tilt, Z/X to zoom) and
automatically tracks the rover's position, rather than relying on
mouse/trackpad drag -- this replaces the native mouse-orbit control (the
script re-asserts its own tracked camera pose every frame, so mouse drags
get overridden), by request since mouse/trackpad control wasn't reliable.

In --live mode, two extra windows run alongside the main 3rd-person view:
the rover's onboard camera feed, and a fixed satellite/GPS-style overhead
view of the whole mission area (doesn't track the rover) showing the
autonomous sweep's coverage trail (yellow) and the route to the pet once
found (blue).

Drives the real paws_nav stack -- MissionFSM for INITIALIZING/SEARCHING/
APPROACHING/COMFORTING, path_planning.plan_path (A*) for the route around
the obstacle field, heading_controller.compute_motor_commands for steering
-- on a Husky rover model in PyBullet. The rover is moved kinematically
each step from the controller output (not physics-driven wheel torques),
same approach as the other sim scripts in this repo.

The "pet sound" plays a real bark clip via macOS `afplay` (falls back to a
print if unavailable) -- there's no real audio pipeline here, SPACE just
stands in for whatever would trigger MissionEvent.TARGET_DETECTED for real
(a mic array, a CV detection, etc).

Requires the paws_sim3d conda env (pybullet has no macOS wheels on PyPI;
see nav/CHECKPOINT.md):

Live, interactive (pet wanders on its own, arrow keys override it, SPACE
triggers, R resets, WASD/Z/X control the camera, IJKL pans/tilts the
onboard camera):

    conda run -n paws_sim3d python scripts/simulate_pet_rescue.py --live

Save a video instead (headless -- auto-triggers the sound after ~1s since
there's no real keyboard in headless mode, using the pet's initial spawn
position). MP4 by default -- GIF compresses this environment's grass
texture and lighting very poorly (30-55MB for one run); pass a .gif path
if you specifically need one anyway:

    conda run -n paws_sim3d python scripts/simulate_pet_rescue.py --save scripts/pet_rescue_demo.mp4
"""

import argparse
import base64
import os
import subprocess
import sys
import time

import numpy as np
import pybullet as p
import pybullet_data

NAV_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, NAV_DIR)
sys.stdout.reconfigure(line_buffering=True)  # so prints show up immediately even when piped (e.g. through grep)

from paws_nav.gps_utils import enu_to_latlon
from paws_nav.heading_controller import compute_motor_commands, wrap_to_180
from paws_nav.lawnmower import generate_lawnmower_path
from paws_nav.mission_fsm import MissionEvent, MissionFSM, Target
from paws_nav.path_planning import CircleObstacle, plan_path
from paws_nav.visual_servo import Detection, compute_target_bearing

# BOUNDS is the full legal-movement world (matches the original larger
# environment -- the pet can still be dragged anywhere in here via arrow
# keys, and A* treats this as the space it's allowed to plan through).
# SEARCH_AREA_BOUNDS is a smaller sub-region within it that the autonomous
# lawnmower sweep and the obstacle field are confined to -- a full sweep
# of the *entire* bigger world spent most of its time over empty grass far
# from the trees/rocks/pet; this keeps that same bigger world (more grass
# to explore, more room to drag the pet into) while keeping the forest and
# the default sweep's amount of ground covered the same as the smaller
# version that worked well.
BOUNDS = ((0.0, 0.0), (80.0, 60.0))
SEARCH_AREA_BOUNDS = ((0.0, 0.0), (40.0, 30.0))
CELL_SIZE_M = 0.4  # keeps the A* grid (~30k cells over the full BOUNDS) fast
# ~Husky half-width + margin, but also needs to absorb how much the
# proportional heading controller cuts corners near waypoints at this
# speed -- 0.5m measured as low as -0.33m *actual* clearance to a tree's
# true radius (i.e. clipping through it) despite the *planned* path
# clearing it by ~0.5m. Empirically swept: 1.0m keeps actual driven
# clearance comfortably positive (~0.58m) across this obstacle field.
INFLATION_M = 1.0

# Rover spawns close to a corner of SEARCH_AREA_BOUNDS, deliberately -- the
# first lawnmower waypoint naturally falls near the closest bbox corner, so
# this keeps that initial "travel to the start of the sweep" leg down to a
# few meters instead of a long trip before the real work (and the base
# marker prop in build_world() sits right here too).
ROVER_START = (3.0, 3.0)
INITIAL_PET_POS = (34.0, 25.0)  # far corner of the search area, through the obstacle field; movable anywhere in BOUNDS in --live

# Autonomous search: the rover sweeps SEARCH_AREA_BOUNDS (not the full,
# bigger BOUNDS) with lawnmower.py's boustrophedon pattern instead of
# idling until SPACE is pressed. Each lawnmower waypoint is a coverage
# milestone, not a literal drivable route -- lawnmower.py ignores
# obstacles by design (per its own docstring), so path_planning.plan_path
# routes each leg between consecutive milestones around the actual
# obstacle field.
LAWNMOWER_SWATH_WIDTH_M = 8.0
PET_MOVE_SPEED_MPS = 4.0  # arrow-key move speed, in world (not camera-relative) ENU directions

# Procedurally generated obstacle field, confined to SEARCH_AREA_BOUNDS
# (not the full BOUNDS) so the forest stays compact and dense rather than
# thinly spread across the whole bigger world. Fixed seed so the layout is
# reproducible run to run, not different every launch.
OBSTACLE_FIELD_SEED = 42
START_CLEAR_RADIUS_M = 4.0  # no obstacles placed within this radius of ROVER_START / INITIAL_PET_POS

NUM_TREES = 8
TREE_RADIUS_RANGE_M = (1.3, 2.3)
TREE_MIN_GAP_M = 1.0  # spacing trees keep from everything else

# Rocks are placed in tight clusters rather than scattered individually --
# a uniform sparse scatter didn't force any real avoidance behavior, since
# there was almost always a wide-open gap nearby. Clusters create genuine
# close-quarters obstacle fields the planner has to route through gaps in
# or go around entirely.
NUM_ROCK_CLUSTERS = 4
ROCKS_PER_CLUSTER = 6
CLUSTER_SPREAD_RADIUS_M = 2.5  # rocks scattered within this radius of a cluster center
CLUSTER_CENTER_MIN_GAP_M = 5.0  # keeps clusters visually/functionally distinct from each other
ROCK_RADIUS_RANGE_M = (0.4, 0.9)
INTRA_CLUSTER_GAP_M = 0.3  # tight spacing within a cluster -- the actual density test


def _generate_obstacle_field(seed=OBSTACLE_FIELD_SEED):
    rng = np.random.default_rng(seed)
    placed = []  # (x, y, radius) of everything placed so far, for spacing checks

    def far_from_starts(x, y, radius):
        if np.hypot(x - ROVER_START[0], y - ROVER_START[1]) < START_CLEAR_RADIUS_M + radius:
            return False
        if np.hypot(x - INITIAL_PET_POS[0], y - INITIAL_PET_POS[1]) < START_CLEAR_RADIUS_M + radius:
            return False
        return True

    def clashes(x, y, radius, min_gap):
        return any(np.hypot(x - ox, y - oy) < radius + orad + min_gap for ox, oy, orad in placed)

    trees = []
    attempts = 0
    while len(trees) < NUM_TREES and attempts < NUM_TREES * 300:
        attempts += 1
        x = rng.uniform(SEARCH_AREA_BOUNDS[0][0] + 3.0, SEARCH_AREA_BOUNDS[1][0] - 3.0)
        y = rng.uniform(SEARCH_AREA_BOUNDS[0][1] + 3.0, SEARCH_AREA_BOUNDS[1][1] - 3.0)
        radius = rng.uniform(*TREE_RADIUS_RANGE_M)
        if not far_from_starts(x, y, radius) or clashes(x, y, radius, TREE_MIN_GAP_M):
            continue
        placed.append((x, y, radius))
        trees.append(CircleObstacle(center=(x, y), radius_m=radius))

    # Force a couple of clusters directly into the corridor between
    # ROVER_START and INITIAL_PET_POS -- otherwise purely random placement
    # can land every cluster off to the side, and the default straight-shot
    # run never actually has to route around one.
    cluster_centers = [(14.0, 10.0), (24.0, 18.0)]
    attempts = 0
    while len(cluster_centers) < NUM_ROCK_CLUSTERS and attempts < NUM_ROCK_CLUSTERS * 300:
        attempts += 1
        cx = rng.uniform(SEARCH_AREA_BOUNDS[0][0] + 5.0, SEARCH_AREA_BOUNDS[1][0] - 5.0)
        cy = rng.uniform(SEARCH_AREA_BOUNDS[0][1] + 5.0, SEARCH_AREA_BOUNDS[1][1] - 5.0)
        if not far_from_starts(cx, cy, CLUSTER_SPREAD_RADIUS_M):
            continue
        if any(np.hypot(cx - ox, cy - oy) < CLUSTER_CENTER_MIN_GAP_M for ox, oy in cluster_centers):
            continue
        cluster_centers.append((cx, cy))

    rocks = []
    for cx, cy in cluster_centers:
        placed_in_cluster = 0
        attempts = 0
        while placed_in_cluster < ROCKS_PER_CLUSTER and attempts < ROCKS_PER_CLUSTER * 200:
            attempts += 1
            angle = rng.uniform(0, 2 * np.pi)
            dist = rng.uniform(0, CLUSTER_SPREAD_RADIUS_M)
            x, y = cx + dist * np.cos(angle), cy + dist * np.sin(angle)
            radius = rng.uniform(*ROCK_RADIUS_RANGE_M)
            if not (SEARCH_AREA_BOUNDS[0][0] < x < SEARCH_AREA_BOUNDS[1][0] and
                    SEARCH_AREA_BOUNDS[0][1] < y < SEARCH_AREA_BOUNDS[1][1]):
                continue
            if not far_from_starts(x, y, radius) or clashes(x, y, radius, INTRA_CLUSTER_GAP_M):
                continue
            placed.append((x, y, radius))
            rocks.append(CircleObstacle(center=(x, y), radius_m=radius))
            placed_in_cluster += 1

    return trees, rocks


TREES, ROCKS = _generate_obstacle_field()
OBSTACLES = TREES + ROCKS

BASE_SPEED = 1.0
KP = 1.5
# No exact top-speed spec for the UGV02 platform was in the PDR pages
# reviewed -- this is a deliberately faster placeholder (~2.7x the original
# 1.5 m/s), not a measured/sourced number. Replace with the real spec if
# it's found.
SIM_SPEED_MPS = 4.0
TURN_RATE_DEG_PER_CMD = 25.0
DT = 0.1
# Kept tight for corner precision (a loose tolerance made the rover switch
# to the next waypoint well before actually reaching the current one,
# cutting corners close enough to clip nearby obstacles -- confirmed by
# comparing planned-path clearance, ~0.5m, against actual driven-trajectory
# clearance, as low as 0.124m, in this obstacle field). The "already closer
# to the next waypoint than this one" check in step() independently
# handles the higher speed's larger per-step travel distance overshooting
# this tolerance, so it doesn't need to be loosened to avoid circling.
WAYPOINT_TOLERANCE_M = 0.3
SAFE_STOP_DISTANCE_M = 2.5  # how close the rover gets to the pet before stopping -- not on top of it

# After-finding sequence (COMFORTING -> DELIVERING -> REPORTING ->
# RETURNING), per the user's spec: a simple timed dwell standing in for
# the real water-dispenser hardware (no actual dispense-complete signal
# to wait on in sim), then a report display window, then auto-return.
# Randomized rather than fixed so repeated missions don't look
# mechanically identical.
DELIVERY_DURATION_RANGE_S = (7.0, 10.0)
REPORT_DISPLAY_DURATION_S = 5.0

# Manual override (dashboard MANUAL OVERRIDE panel). FORWARD/BACKWARD/
# STOP are "sticky" -- a command stays in effect (continuous movement
# every sim step) until a different command arrives, since the
# dashboard buttons are simple click events (see script.js), not
# held-key/mousedown-mouseup pairs, and continuous drive-until-told-
# otherwise is the expected behavior for those. Reuses the autonomous
# rover's own speed so manual driving feels consistent with autonomous
# driving, not a separate slower "creep" mode.
MANUAL_MOVE_SPEED_MPS = SIM_SPEED_MPS
# LEFT/RIGHT are NOT sticky -- a single bounded turn per click, applied
# once. First built sticky (continuous rotation until a different
# command arrived), matching FORWARD/BACKWARD -- live-tested and found
# to be the wrong call specifically for turning: clicking LEFT once and
# having the rover spin indefinitely (only stoppable by another click)
# reads as broken, not "still turning," the way continuous forward
# motion does. A bounded nudge per click is what "turn left" actually
# means for a one-shot button.
MANUAL_TURN_STEP_DEG = 30.0
MANUAL_COMMANDS = {"FORWARD", "BACKWARD", "STOP"}
MANUAL_TURN_COMMANDS = {"LEFT", "RIGHT"}

HUSKY_SPAWN_Z = 0.15
TRAIL_MARKER_EVERY_N_STEPS = 8
# render_onboard_camera costs ~115-180ms on this scene regardless of
# renderer choice (scene complexity, not resolution, is the bottleneck --
# see its docstring). Calling it every simulation step would stall
# keyboard responsiveness (SPACE/R presses can land entirely between two
# slow polls and never register), so it's only re-rendered every Nth step
# in --live; the cv2 window keeps showing the last rendered frame in
# between, which still reads as "live" at a few Hz.
ONBOARD_RENDER_EVERY_N_STEPS = 3

# Dog model: raw OBJ vertex extents are (x=9.36, y=38.67, z=26.53) in its own
# unit system, Z-up (authored in 3ds Max, which matches pybullet's Z-up
# world -- no axis remapping needed). Scaled to ~1.2m nose-to-tail --
# noticeably bigger than a real Cattle Dog (true life-size would be ~0.7m)
# but comparable to the Husky's own footprint, so it stays legible from the
# default zoomed-out camera instead of blending into the checkered ground.
DOG_OBJ_PATH = os.path.join(NAV_DIR, "13463_Australian_Cattle_Dog_v3.obj")
DOG_MODEL_SCALE = 1.2 / 38.6728
DOG_BARK_MP3 = os.path.join(NAV_DIR, "dragon-studio-free-dog-bark-419014.mp3")
GRASS_TEXTURE_PATH = os.path.join(NAV_DIR, "grass_texture.png")  # procedurally generated, see nav/CHECKPOINT.md
PET_GROUND_Z = 0.05  # small clearance so the mesh doesn't z-fight the ground plane
# Well outside BOUNDS/camera view -- "hides" the rescued pet by just
# relocating it (reusing set_pet_pose, same as everywhere else the pet
# moves) rather than fiddling with mesh visibility/alpha, which is more
# fragile across renderers. R-reset brings it back automatically, since
# reset already repositions the pet to INITIAL_PET_POS via a fresh
# PetWanderer -- no separate "show it again" logic needed.
PET_HIDDEN_POS = (-50.0, -50.0)
AUTO_TRIGGER_AFTER_STEPS = 20  # headless (--save) mode only; --live waits for SPACE

# Starting camera pose. Lower pitch than a top-down map view, for a more
# head-on/eye-level feel. The look-at target tracks the rover's live
# position every frame in both --live and the headless GIF renderer.
CAMERA_DISTANCE = 26.0
CAMERA_YAW = -40.0
CAMERA_PITCH = -20.0

# Keyboard camera controls (--live only): WASD orbits/tilts, Z/X zooms.
# Chosen instead of mouse-drag/scroll, which wasn't reliable/pleasant to use.
CAMERA_YAW_SPEED_DEG_PER_SEC = 60.0
CAMERA_PITCH_SPEED_DEG_PER_SEC = 40.0
CAMERA_ZOOM_SPEED_MPS = 10.0
CAMERA_PITCH_MIN = -85.0  # near-vertical top-down
CAMERA_PITCH_MAX = -5.0  # near-horizontal, head-on
CAMERA_DISTANCE_MIN = 3.0
CAMERA_DISTANCE_MAX = 40.0
CAMERA_LOOK_AT_Z = 0.3  # look slightly above ground level, not exactly at it

# Onboard rover camera: a second live feed rendered from the rover's own
# position/heading (not PyBullet's debug visualizer camera -- a separate
# p.getCameraImage() call each frame), shown in its own OpenCV window
# alongside the main 3D view. Mounted slightly forward and above the
# rover's body origin so it isn't looking through its own mesh.
ONBOARD_CAM_WIDTH = 424
ONBOARD_CAM_HEIGHT = 240
ONBOARD_CAM_FOV_DEG = 70.0
ONBOARD_CAM_NEAR = 0.05
ONBOARD_CAM_FAR = 50.0
ONBOARD_CAM_HEIGHT_ABOVE_BASE = 0.35
ONBOARD_CAM_FORWARD_OFFSET_M = 0.35
ONBOARD_CAM_WINDOW_NAME = "Rover Onboard Camera"

# Satellite/GPS-style overhead view: a third live window, fixed over the
# whole BOUNDS area rather than tracking the rover (unlike the 3rd-person
# and onboard cameras) -- a real top-down render of the actual scene, not
# a separate schematic map, so trail markers and planned-path markers
# (already drawn as pybullet bodies) show up here for free.
SATELLITE_CAM_WIDTH = 640
SATELLITE_CAM_HEIGHT = 480
# Fixed altitude, paired with SATELLITE_CAM_FOV_DEG so the full 80x60m
# BOUNDS fits in frame with ~10% margin on both axes: at 80m altitude and
# a 45deg vertical FOV, visible ground is ~88.4m wide x 66.3m tall.
SATELLITE_CAM_HEIGHT_M = 80.0
SATELLITE_CAM_FOV_DEG = 45.0
SATELLITE_CAM_NEAR = 1.0
SATELLITE_CAM_FAR = 150.0
SATELLITE_VIEW_WINDOW_NAME = "Satellite View"
# Same reasoning as ONBOARD_RENDER_EVERY_N_STEPS -- a full-scene render
# costs ~115-180ms regardless of window size, so it's throttled rather
# than called every simulation step.
SATELLITE_RENDER_EVERY_N_STEPS = 5
SATELLITE_CENTER = ((BOUNDS[0][0] + BOUNDS[1][0]) / 2.0, (BOUNDS[0][1] + BOUNDS[1][1]) / 2.0)

KEY_W = ord("w")
KEY_A = ord("a")
KEY_S = ord("s")
KEY_D = ord("d")
KEY_ZOOM_IN = ord("z")
KEY_ZOOM_OUT = ord("x")

# Onboard camera pan/tilt controls (--live only): I/K tilt up/down, J/L pan
# left/right, independent of the rover's own heading -- lets you look
# around from the rover's camera without turning the whole rover.
KEY_ONBOARD_TILT_UP = ord("i")
KEY_ONBOARD_TILT_DOWN = ord("k")
KEY_ONBOARD_PAN_LEFT = ord("j")
KEY_ONBOARD_PAN_RIGHT = ord("l")
ONBOARD_PAN_SPEED_DEG_PER_SEC = 60.0
ONBOARD_TILT_SPEED_DEG_PER_SEC = 45.0
ONBOARD_PAN_MAX_DEG = 90.0  # +/- swivel range from straight ahead
ONBOARD_TILT_MIN_DEG = -45.0  # down
ONBOARD_TILT_MAX_DEG = 45.0  # up

# World position for the on-screen status text -- picked (empirically, by
# rendering a marker there and checking the frame) to land near the bottom
# of the initial camera view, clear of the rover/trees/pet.
STATUS_TEXT_POS = [2.0, 2.0, 0.5]
FAIL_MESSAGE_POS = [2.0, 2.0, 1.2]
FAIL_MESSAGE_DURATION_STEPS = 30  # ~3s at DT=0.1

SPACEBAR = 32
RESET_KEY = ord("r")

# Dashboard bridge (--dashboard-url, --live only): this sim connects to
# Samantha's Flask-SocketIO dashboard server as a python-socketio Client
# and emits real telemetry into it, replacing her simulated_rover_worker
# placeholder (disabled server-side via PAWS_FAKE_TELEMETRY, see app.py).
# Matches her dashboard's own placeholder GPS origin so the map centers
# on the same real-world spot -- our ENU (0,0) isn't literally her
# starting marker (ROVER_START is a few meters off), which is fine at
# real-world map scale.
DASHBOARD_GPS_ORIGIN = (42.3868, -72.5301)
# ~1 update/second at DT=0.1s -- matches Samantha's original worker's
# cadence (socketio.sleep(1)) and the map's 0.5s pan animation; the sim
# itself still steps at full DT, this only throttles what's sent out.
DASHBOARD_EMIT_EVERY_N_STEPS = 10
# Fields we have no real sensor/model for yet (no hardware, no battery
# model, etc.) -- sent as fixed placeholders so telemetry_update doesn't
# leave them blank now that Samantha's random worker is disabled. Same
# spirit as her original placeholders, just static instead of randomized
# since a flickering fake number reads worse than a steady honest one.
DASHBOARD_PLACEHOLDER_TELEMETRY = {
    "battery": 90.0,
    "signal": 85,
    "temperature": 25.0,
    "ultrasonic": 1.5,
    "ambient_light": 70,
    "water_ml": 150,
    "distress_score": 0,
}

# Human-readable mission_event messages for FSM state transitions we
# expect to see in this demo. Falls back to a generic message for any
# transition not listed here (e.g. states this demo's FSM never reaches).
DASHBOARD_TRANSITION_MESSAGES = {
    ("SEARCHING", "APPROACHING"): "Target detected -- approaching.",
    ("APPROACHING", "SEARCHING"): "Target lost -- resuming search.",
    ("APPROACHING", "COMFORTING"): "Reached the pet.",
    ("COMFORTING", "DELIVERING"): "Delivering water to the pet.",
    # REPORTING -> RETURNING is deliberately not listed here -- it needs
    # sim.report_message's real coordinates, passed via emit_dashboard_
    # event's message_override, not a static string.
}


def connect_dashboard(url):
    """Connect to the dashboard as a Socket.IO client. Non-fatal on
    failure -- the PyBullet demo should still run standalone if the
    dashboard isn't up (e.g. testing without it, or it crashed).
    """
    import socketio

    sio = socketio.Client()
    try:
        sio.connect(url, wait_timeout=5)
        print(f"Connected to dashboard at {url}")
        return sio
    except Exception as e:
        print(f"Could not connect to dashboard at {url} ({e}) -- continuing without it")
        return None


def emit_dashboard_telemetry(sio, sim, speed_mps, fusion_confidence=0.0):
    lat, lon = enu_to_latlon(sim.pos[0], sim.pos[1], *DASHBOARD_GPS_ORIGIN)
    sio.emit("gps_update", {
        "latitude": float(lat), "longitude": float(lon),
        "satellites": 9, "hdop": 0.9,
    })
    # sim.goal is only set once a target has actually been acquired
    # (trigger_pet_sound, manual SPACE or auto-triggered) -- None while
    # SEARCHING, which the dashboard shows as "-- m".
    distance_to_pet_m = round(float(np.linalg.norm(sim.goal - sim.pos)), 2) if sim.goal is not None else None
    sio.emit("telemetry_update", {
        **DASHBOARD_PLACEHOLDER_TELEMETRY,
        "speed": round(float(speed_mps), 2),
        "fusion_confidence": round(float(fusion_confidence), 1),
        "distance_to_pet_m": distance_to_pet_m,
    })


def emit_dashboard_event(sio, from_state, to_state, message_override=None):
    message = message_override or DASHBOARD_TRANSITION_MESSAGES.get(
        (from_state, to_state), f"State changed: {from_state} -> {to_state}",
    )
    sio.emit("mission_event", {"message": message})
    sio.emit("mission_update", {"state": to_state})


DASHBOARD_FRAME_JPEG_QUALITY = 70  # lower than default (95) -- these go out over a socket every render cycle, size matters more than max fidelity here


def emit_dashboard_frame(sio, event_name, frame_bgr):
    """Encode a BGR frame (same format render_onboard_camera/
    render_satellite_view already return) as base64 JPEG and emit it.
    Reuses whatever frame was already rendered this cycle -- no extra
    PyBullet render call, just an encode + socket send on top of the
    existing onboard/satellite throttling.
    """
    import cv2

    ok, buf = cv2.imencode(".jpg", frame_bgr, [int(cv2.IMWRITE_JPEG_QUALITY), DASHBOARD_FRAME_JPEG_QUALITY])
    if not ok:
        return
    sio.emit(event_name, {"jpg": base64.b64encode(buf).decode("ascii")})


# Detection (YOLO) does NOT run in this process -- confirmed via direct
# testing that running YOLO inference here crashes (segfault) as soon as
# a real cv2 window is showing frames, specific to cv2.imshow + torch in
# the same process on this machine (unrelated to pybullet -- reproduced
# with pybullet in headless DIRECT mode with no crash, only broke once a
# real cv2.imshow window was involved). Detection instead runs in the
# dashboard's own process (paws-dashboard/app.py's
# handle_onboard_frame_from_sim), which never touches cv2 windows or
# pybullet -- see the detection_state/dashboard_sio.on("detection_update")
# wiring in run_live below for how results come back.
#
# How many confident detections while SEARCHING before auto-triggering
# the same interrupt-and-approach path SPACE already exercises.
#
# Originally required a streak (3 detections at 55% confidence, matching
# Samantha's own dashboard debounce), loosened once to 2/40%, and still
# didn't fire across 4 real, confirmed "dog" sightings on a live run --
# dropped to requiring just 1 now. The "consecutive" requirement itself
# turned out to be the problem, not the specific numbers: the full
# round trip (sim renders a frame -> network -> detection_worker's YOLO
# predict -> network back) takes long enough that two genuinely-positive
# detections rarely land back-to-back before an intervening frame (taken
# after the dog has already moved out of the narrow 70deg onboard FOV,
# since the rover keeps moving/turning the whole time) reports "not
# detected" and resets the streak to 0. A single confident sighting is
# enough on its own to be a real detection, not a fluke -- the dog/cat
# class filter in detect_animal() already rejects the misclassifications
# seen during feasibility testing (e.g. "frisbee" at close range,
# "horse" at long range), so anything that reaches here already cleared
# that bar.
AUTO_TRIGGER_CONSECUTIVE_DETECTIONS = 1
AUTO_TRIGGER_MIN_CONFIDENCE = 40.0  # percent -- comfortably above YOLO_CONF_THRESHOLD's 35% box-selection floor

# Camera-based maneuvering (APPROACHING only): steer using
# visual_servo.compute_target_bearing() off the live detection's
# bounding box instead of the planned A* path's own bearing, whenever a
# detection has arrived recently enough to trust it's still describing
# roughly where the pet is right now -- the detection round trip (sim ->
# network -> detection_worker's YOLO predict() -> network back) isn't
# instant, so a detection from a second ago could already be stale if
# the rover or pet has moved meaningfully since. Falls back to the
# existing (already reliable) A* path-following whenever the pet isn't
# in frame or the last detection is older than this.
VISUAL_SERVO_FRESHNESS_S = 1.0


def enu_bearing_deg(delta_east, delta_north):
    """Compass bearing (0=N, 90=E) of an ENU displacement -- same
    ENU-native convention used by the other sim scripts.
    """
    return np.degrees(np.arctan2(delta_east, delta_north)) % 360.0


MIN_LEG_LENGTH_M = 1.5


def _drop_short_segments(path, min_length_m=MIN_LEG_LENGTH_M):
    """Filter out intermediate waypoints that create segments shorter than
    min_length_m. A*'s grid-based path can end with a very short final
    corrective segment (seen as low as ~0.57m) that requires a sharp turn
    -- shorter than the rover's turning radius at this speed can actually
    complete, so instead of ever crossing past that waypoint it loops
    around it forever. Always keeps the first and last point of the path.
    """
    if len(path) <= 2:
        return path
    filtered = [path[0]]
    for i in range(1, len(path) - 1):
        if np.linalg.norm(path[i] - filtered[-1]) >= min_length_m:
            filtered.append(path[i])
    # The loop above only guards spacing *between* intermediate points --
    # it doesn't stop the last one from being too close to the goal, which
    # is exactly where the short-segment bug was actually observed. Pop
    # back further until the final approach is long enough too.
    while len(filtered) > 1 and np.linalg.norm(path[-1] - filtered[-1]) < min_length_m:
        filtered.pop()
    filtered.append(path[-1])
    return np.array(filtered)


def play_pet_sound():
    try:
        subprocess.Popen(["afplay", DOG_BARK_MP3])
    except (FileNotFoundError, OSError):
        pass
    print("*** WOOF WOOF *** (pet sound triggered)")


# Pet wandering (--live only -- headless --save keeps the pet fixed at
# INITIAL_PET_POS, same as before, since a recorded demo doesn't benefit
# from it). Slower than the rover -- an ambling pace, not a chase.
PET_WANDER_SPEED_MPS = 1.2
PET_WANDER_WAYPOINT_TOLERANCE_M = 0.4  # loose is fine, this is cosmetic movement, not a rover with a turning-radius constraint
# Matches the rover's own INFLATION_M (not a smaller value) -- this is
# the clearance the pet's own movement uses when picking wander targets,
# but it's also implicitly a promise that anywhere the pet ends up is
# reachable by the rover later. A smaller pet-only inflation was tried
# first and caused a real bug: the pet could end up walking distance
# from an obstacle but still inside the rover's larger inflated planning
# margin around it, so trigger_pet_sound (SPACE) would fail with
# "inside an (inflated) obstacle" even though the pet looked completely
# clear on screen, right next to the rover. Keeping both inflations
# equal guarantees any spot the pet can stand at is a spot the rover can
# actually plan a path to.
PET_WANDER_INFLATION_M = INFLATION_M
PET_WANDER_MIN_LEG_LENGTH_M = 0.5
PET_WANDER_RETARGET_ATTEMPTS = 50  # rejection-sampling cap when picking a new random wander target


class PetWanderer:
    """Autonomous wander behavior for the pet, confined to
    SEARCH_AREA_BOUNDS (the same forest the autonomous sweep covers, so
    the pet stays findable) and routed around obstacles via the same
    path_planning.plan_path A* the rover itself uses -- not a raw random
    walk -- so it never wanders through a tree/rock and never ends up
    somewhere trigger_pet_sound can't reach. Arrow keys can still
    override it directly (see run_live): holding one moves the pet
    manually and cancels the current wander path, so the next release
    picks a fresh target from wherever it was left, same demo flexibility
    as before wandering existed.
    """

    def __init__(self, start_pos):
        self.pos = np.array(start_pos, dtype=float)
        self._rng = np.random.default_rng()
        self.path = None
        self.wp_idx = 1
        self._pick_new_target()

    def _pick_new_target(self):
        for _ in range(PET_WANDER_RETARGET_ATTEMPTS):
            candidate = (
                self._rng.uniform(SEARCH_AREA_BOUNDS[0][0], SEARCH_AREA_BOUNDS[1][0]),
                self._rng.uniform(SEARCH_AREA_BOUNDS[0][1], SEARCH_AREA_BOUNDS[1][1]),
            )
            if any(
                np.hypot(candidate[0] - o.center[0], candidate[1] - o.center[1]) < o.radius_m + PET_WANDER_INFLATION_M
                for o in OBSTACLES
            ):
                continue
            try:
                path = _drop_short_segments(
                    plan_path(tuple(self.pos), candidate, SEARCH_AREA_BOUNDS, CELL_SIZE_M, OBSTACLES, PET_WANDER_INFLATION_M),
                    min_length_m=PET_WANDER_MIN_LEG_LENGTH_M,
                )
            except ValueError:
                continue
            self.path = path
            self.wp_idx = 1 if len(path) > 1 else 0
            return
        # No valid target found in PET_WANDER_RETARGET_ATTEMPTS tries --
        # extremely unlikely at this obstacle density/area, but step()
        # just retries next call rather than getting stuck raising.
        self.path = None

    def cancel(self):
        """Drop the current path -- called on manual (arrow-key) override
        so the pet doesn't try to resume a stale route once released."""
        self.path = None

    def step(self, dt):
        if self.path is None or self.wp_idx >= len(self.path):
            self._pick_new_target()
            if self.path is None:
                return
        target_wp = self.path[self.wp_idx]
        delta = target_wp - self.pos
        dist = np.linalg.norm(delta)
        if dist <= PET_WANDER_WAYPOINT_TOLERANCE_M:
            if self.wp_idx < len(self.path) - 1:
                self.wp_idx += 1
            else:
                self._pick_new_target()
            return
        step_dist = min(PET_WANDER_SPEED_MPS * dt, dist)
        self.pos = self.pos + (delta / dist) * step_dist


class PetRescueSim:
    def __init__(self):
        self.pos = np.array(ROVER_START, dtype=float)
        self.heading_deg = 0.0
        self.fsm = MissionFSM()
        self.fsm.handle_event(MissionEvent.INIT_COMPLETE)  # -> SEARCHING
        self.path = None
        self.goal = None
        self.wp_idx = 1
        self.done = False
        # Set by start_return_home() (dashboard RETURN_HOME button, via
        # run_live's manual-control wiring) -- takes over step() from
        # whatever the FSM was doing (SEARCHING/APPROACHING), same
        # "interrupt from wherever the rover currently is" pattern as
        # trigger_pet_sound, just routing home instead of to the pet.
        self.manual_return_active = False

        # After-finding sequence (COMFORTING -> DELIVERING -> REPORTING ->
        # RETURNING). delivery_duration_s is randomized per mission within
        # DELIVERY_DURATION_RANGE_S each time COMFORTING is entered, not a
        # fixed constant -- see _step_comforting. report_message holds the
        # pet's real coordinates once computed (_step_delivering), for
        # both the on-screen display and the dashboard mission_event.
        # pet_rescued flips True the instant REPORTING ends (entering
        # RETURNING) -- run_live watches it (edge-triggered) to hide the
        # pet model and show "mission complete", since that's a view-layer
        # effect this pure-logic class doesn't touch PyBullet to do itself.
        self.delivery_elapsed_s = 0.0
        self.delivery_duration_s = 0.0
        self.report_elapsed_s = 0.0
        self.report_message = None
        self.pet_rescued = False

        # Autonomous search state. search_waypoints are lawnmower coverage
        # milestones (obstacles ignored, per lawnmower.py); each leg
        # between consecutive milestones is routed with plan_path/A* so
        # the rover actually avoids the field's trees/rocks while
        # sweeping. search_exhausted means full coverage finished without
        # a detection -- the rover just idles at that point (no
        # give-up/re-search behavior defined yet).
        corners = [
            (SEARCH_AREA_BOUNDS[0][0], SEARCH_AREA_BOUNDS[0][1]), (SEARCH_AREA_BOUNDS[1][0], SEARCH_AREA_BOUNDS[0][1]),
            (SEARCH_AREA_BOUNDS[1][0], SEARCH_AREA_BOUNDS[1][1]), (SEARCH_AREA_BOUNDS[0][0], SEARCH_AREA_BOUNDS[1][1]),
        ]
        self.search_waypoints = generate_lawnmower_path(corners, LAWNMOWER_SWATH_WIDTH_M, start_corner=ROVER_START)
        self.search_leg_idx = 0
        self.search_exhausted = False
        self._plan_next_search_leg()

    def _plan_next_search_leg(self):
        """Plan an obstacle-avoiding route to the next lawnmower coverage
        waypoint. Skips (rather than getting stuck on) a leg whose target
        falls inside an obstacle's inflated footprint -- lawnmower.py
        doesn't know about obstacles, so this can legitimately happen.

        Loops back to the first waypoint once a full pass completes
        without a detection, rather than idling forever at the last
        waypoint (confirmed live: the rover can genuinely finish the
        whole sweep without spotting the pet, since it wanders on its
        own -- a second pass has a real chance of finding it where the
        first one didn't). SPACE and auto-trigger both still work
        mid-sweep regardless of which pass this is.

        Bounded (not a bare `while True`) as a safety net against
        looping forever recomputing failed A* plans if the rover is
        ever truly boxed in with nowhere reachable -- extremely
        unlikely given the obstacle field's clearances, but a bare
        infinite loop inside a single step() call would hang the whole
        real-time simulation if it ever happened.
        """
        attempts = 0
        max_attempts = len(self.search_waypoints) * 2  # a full pass, plus room for the loop-back
        while attempts < max_attempts:
            attempts += 1
            if self.search_leg_idx >= len(self.search_waypoints):
                self.search_leg_idx = 0
                print("Search area fully covered without finding the pet -- sweeping again.")
            target = self.search_waypoints[self.search_leg_idx]
            try:
                self.path = _drop_short_segments(
                    plan_path(tuple(self.pos), tuple(target), BOUNDS, CELL_SIZE_M, OBSTACLES, INFLATION_M)
                )
            except ValueError:
                self.search_leg_idx += 1
                continue
            self.wp_idx = 1 if len(self.path) > 1 else 0
            if len(self.path) > 1:
                self.heading_deg = enu_bearing_deg(*(self.path[1] - self.path[0]))
            return
        # Genuinely can't reach anywhere in the search area from here --
        # idle rather than spin. See docstring; not expected in practice.
        self.search_exhausted = True
        self.path = None

    def trigger_pet_sound(self, pet_pos):
        """Attempt to plan a path to `pet_pos` and start approaching,
        interrupting the autonomous search from wherever the rover
        currently is.

        Returns (True, None) on success. Returns (False, message) -- and
        leaves the FSM in SEARCHING -- if `pet_pos` is unreachable, e.g.
        moved inside a tree or outside the bounds, so a live user can just
        move it somewhere valid and press SPACE again. The message is for
        on-screen display (run_live), since a live user watching the
        PyBullet window never sees stdout.
        """
        if self.fsm.state.name != "SEARCHING":
            print(f"SPACE ignored -- FSM is in {self.fsm.state.name}, not SEARCHING (press R to reset if this is unexpected)")
            return False, None

        try:
            path = _drop_short_segments(
                plan_path(tuple(self.pos), tuple(pet_pos), BOUNDS, CELL_SIZE_M, OBSTACLES, INFLATION_M)
            )
        except ValueError as e:
            print(f"SPACE pressed but pet unreachable from {tuple(self.pos)} to {tuple(pet_pos)}: {e}")
            return False, "Can't reach the pet from there -- move it and try again"

        play_pet_sound()
        self.fsm.handle_event(MissionEvent.TARGET_DETECTED, target=Target(label="pet", confidence=1.0))
        self.path = path
        self.goal = np.array(pet_pos, dtype=float)
        self.wp_idx = 1
        if len(self.path) > 1:
            self.heading_deg = enu_bearing_deg(*(self.path[1] - self.path[0]))
        return True, None

    def start_return_home(self):
        """Plan a path back to ROVER_START and take over step() with it,
        interrupting whatever the rover was doing (SEARCHING or
        APPROACHING) -- triggered by the dashboard's RETURN_HOME button.
        Doesn't touch the FSM state itself (still shows SEARCHING/
        APPROACHING on the dashboard while returning) -- this is a
        movement override, not a mission-state change; mission_fsm's
        RETURNING state isn't reachable from here without transitions
        this demo doesn't define yet.

        Returns (True, None) on success, (False, message) if no path
        home exists from the current position (e.g. boxed in).
        """
        try:
            path = _drop_short_segments(
                plan_path(tuple(self.pos), ROVER_START, BOUNDS, CELL_SIZE_M, OBSTACLES, INFLATION_M)
            )
        except ValueError as e:
            print(f"RETURN_HOME failed from {tuple(self.pos)}: {e}")
            return False, "Can't path home from here"

        self.manual_return_active = True
        self.path = path
        self.wp_idx = 1 if len(path) > 1 else 0
        if len(self.path) > 1:
            self.heading_deg = enu_bearing_deg(*(self.path[1] - self.path[0]))
        return True, None

    def step(self, visual_bearing_deg=None):
        """visual_bearing_deg: a live camera-derived target bearing (see
        run_live's visual-servo wiring), used instead of the planned
        A* path's own bearing while APPROACHING and the pet is actually
        visible in the onboard camera right now. None (the default, and
        always the case in headless mode, which has no live detection)
        falls back to following the planned path exactly as before --
        camera-based maneuvering is additive, not a replacement for the
        existing path-following, which stays as the fallback whenever
        the pet drops out of view.
        """
        if self.done:
            return
        if self.manual_return_active:
            if self._advance_along_path():
                self.manual_return_active = False
            return
        if self.fsm.state.name == "SEARCHING":
            self._step_searching()
        elif self.fsm.state.name == "APPROACHING":
            self._step_approaching(visual_bearing_deg)
        elif self.fsm.state.name == "COMFORTING":
            self._step_comforting()
        elif self.fsm.state.name == "DELIVERING":
            self._step_delivering()
        elif self.fsm.state.name == "REPORTING":
            self._step_reporting()
        elif self.fsm.state.name == "RETURNING":
            self._step_returning()

    def _step_searching(self):
        if self.search_exhausted or self.path is None:
            return  # full coverage swept, nothing left to do until triggered
        if self._advance_along_path():
            self.search_leg_idx += 1
            self._plan_next_search_leg()

    def _step_approaching(self, visual_bearing_deg=None):
        # Check against the true goal every step, not just once we happen
        # to be chasing the final waypoint -- A*'s simplified path often
        # bunches its last couple of waypoints close together near the
        # goal, so by the time wp_idx reaches the last index the rover can
        # already be well inside the safe-stop radius. Checking the actual
        # goal distance directly avoids stopping right on top of the pet.
        # Deliberately still ground-truth/distance-based, not vision-based
        # (e.g. bounding-box area) -- this stop condition is already
        # tested and reliable; camera-based maneuvering only replaces how
        # the rover *steers* on the way in, not how it decides "arrived".
        if np.linalg.norm(self.goal - self.pos) <= SAFE_STOP_DISTANCE_M:
            self.fsm.handle_event(MissionEvent.TARGET_REACHED)  # -> COMFORTING
            return
        if visual_bearing_deg is not None:
            self._advance_visual(visual_bearing_deg)
        else:
            self._advance_along_path()

    def _step_comforting(self):
        """Instant pass-through -- no distinct comforting behavior/timer
        was specified, so this just starts the actually-specified part
        (delivering water) immediately. Still a real FSM state visit,
        matching the state machine diagram and mission_fsm.py's
        transition table, just a one-tick one.
        """
        self.delivery_elapsed_s = 0.0
        self.delivery_duration_s = float(np.random.uniform(*DELIVERY_DURATION_RANGE_S))
        self.fsm.handle_event(MissionEvent.COMFORT_COMPLETE)  # -> DELIVERING

    def _step_delivering(self):
        """Simple timed dwell standing in for the real water-dispenser
        hardware, which doesn't exist in sim -- there's no actual
        dispense-complete signal to wait on, so a randomized duration
        (DELIVERY_DURATION_RANGE_S) is the whole model. Builds the
        report message here (not in _step_reporting) so it's ready the
        instant REPORTING is entered, using the pet's real coordinates
        at self.goal -- "dog's location sent to operator," per spec.
        """
        self.delivery_elapsed_s += DT
        if self.delivery_elapsed_s < self.delivery_duration_s:
            return
        lat, lon = enu_to_latlon(self.goal[0], self.goal[1], *DASHBOARD_GPS_ORIGIN)
        self.report_message = f"Pet located at {lat:.6f}, {lon:.6f} -- report sent to operator."
        self.report_elapsed_s = 0.0
        self.fsm.handle_event(MissionEvent.DELIVERY_COMPLETE)  # -> REPORTING

    def _step_reporting(self):
        """Holds the report message on screen for REPORT_DISPLAY_DURATION_S
        before moving on -- "give it 5s for the dog to disappear" per
        spec. self.pet_rescued flips True the instant this ends (entering
        RETURNING); run_live watches that flag to actually hide the pet
        model and show "mission complete," since this class doesn't
        touch PyBullet itself.
        """
        self.report_elapsed_s += DT
        if self.report_elapsed_s < REPORT_DISPLAY_DURATION_S:
            return
        self.pet_rescued = True
        self.path = None  # force _step_returning to plan a fresh path home
        self.fsm.handle_event(MissionEvent.REPORT_SENT)  # -> RETURNING

    def _step_returning(self):
        """Auto-triggered return home once the after-finding sequence
        completes. Reuses the same A* path-home planning as the manual
        RETURN_HOME (start_return_home()), but drives it through the
        FSM's own RETURNING state instead of the separate
        manual_return_active flag -- unlike the manual dashboard button
        (which deliberately bypasses FSM state so it can interrupt from
        anywhere), this auto-return *is* the mission's real final phase,
        so the dashboard should genuinely show RETURNING, not whatever
        state was active before.
        """
        if self.path is None:
            try:
                self.path = _drop_short_segments(
                    plan_path(tuple(self.pos), ROVER_START, BOUNDS, CELL_SIZE_M, OBSTACLES, INFLATION_M)
                )
            except ValueError as e:
                print(f"Auto return-home failed from {tuple(self.pos)}: {e} -- stopping in place")
                self.done = True
                return
            self.wp_idx = 1 if len(self.path) > 1 else 0
            if len(self.path) > 1:
                self.heading_deg = enu_bearing_deg(*(self.path[1] - self.path[0]))
        if self._advance_along_path():
            self.done = True  # home -- mission fully complete, matches RETURNING being terminal in mission_fsm

    def _advance_visual(self, target_bearing_deg):
        """One kinematic step steering toward a live camera-derived
        bearing instead of self.path's next waypoint -- doesn't touch
        self.path/self.wp_idx at all, so if the pet drops out of view
        again next step, _advance_along_path picks back up from
        wherever the rover ended up, still working toward the same
        goal. No separate A* replan needed for this handoff.
        """
        left, right = compute_motor_commands(self.heading_deg, target_bearing_deg, BASE_SPEED, KP)
        self.heading_deg = wrap_to_180(self.heading_deg + (right - left) * TURN_RATE_DEG_PER_CMD)
        heading_rad = np.radians(self.heading_deg)
        step_vec = SIM_SPEED_MPS * DT * np.array([np.sin(heading_rad), np.cos(heading_rad)])
        self.pos = np.clip(self.pos + step_vec, BOUNDS[0], BOUNDS[1])

    def _advance_along_path(self):
        """Drive one kinematic step toward self.path[self.wp_idx],
        auto-advancing wp_idx as waypoints are reached/passed. Returns
        True once the final waypoint of self.path has been reached, so
        callers (search-leg vs. pet-approach) can react to "done with this
        path" in their own way.
        """
        target_wp = self.path[self.wp_idx]
        delta = target_wp - self.pos
        dist_to_current = np.linalg.norm(delta)
        has_next = self.wp_idx < len(self.path) - 1

        # Advance either on tight arrival (tolerance kept small for corner
        # precision -- see WAYPOINT_TOLERANCE_M) or, independent of that
        # tolerance/step size, once the rover has crossed past the
        # waypoint along this segment's direction of travel -- this is
        # what actually prevents circling at higher speeds, not a loose
        # tolerance. (An earlier version tried "closer to the next
        # waypoint than this one," but that misfires on sharp turns --
        # exactly where the path zigzags around obstacles -- since the
        # next point can be geometrically closer purely because the path
        # bends back, not because the current waypoint was reached.)
        #
        # Applied to the *final* waypoint too, not just intermediate ones
        # (dropped the earlier "and has_next" guard here) -- found via
        # start_return_home() circling forever a few dozen cm from
        # ROVER_START: at this speed, one step's travel (0.4m) exceeds
        # WAYPOINT_TOLERANCE_M (0.3m), and the final waypoint had no
        # "crossed past" fallback to fall back on the way intermediate
        # waypoints already did, so it just orbited the goal indefinitely.
        # Search legs and pet-approach never hit this in the wild: search
        # legs' final points are open-space sweep targets usually
        # approached at an angle that lands within tolerance without
        # needing the fallback, and pet-approach stops on its own
        # SAFE_STOP_DISTANCE_M check well before ever reaching the
        # literal final waypoint. RETURN_HOME is the first path in this
        # codebase that actually needs to converge exactly on a specific
        # point with no other stopping condition, which is what exposed it.
        should_advance = dist_to_current <= WAYPOINT_TOLERANCE_M
        if not should_advance:
            prev_wp = self.path[self.wp_idx - 1] if self.wp_idx > 0 else self.pos
            segment_dir = target_wp - prev_wp
            if np.dot(segment_dir, segment_dir) > 1e-9:
                should_advance = np.dot(self.pos - target_wp, segment_dir) > 0

        reached_final = False
        if should_advance:
            if has_next:
                self.wp_idx += 1
                target_wp = self.path[self.wp_idx]
                delta = target_wp - self.pos
            else:
                reached_final = True

        target_bearing = enu_bearing_deg(delta[0], delta[1])
        left, right = compute_motor_commands(self.heading_deg, target_bearing, BASE_SPEED, KP)
        self.heading_deg = wrap_to_180(self.heading_deg + (right - left) * TURN_RATE_DEG_PER_CMD)
        heading_rad = np.radians(self.heading_deg)
        step_vec = SIM_SPEED_MPS * DT * np.array([np.sin(heading_rad), np.cos(heading_rad)])
        # Clamped to BOUNDS -- a lawnmower waypoint can sit exactly at a
        # field corner, and the "passed this waypoint" overshoot check
        # above can push the rover minutely past it. Without this, that
        # left self.pos just outside BOUNDS, which made every subsequent
        # leg's plan_path call fail instantly (start point out of bounds)
        # and cascade through all remaining legs in one step with no
        # actual movement -- confirmed by tracing search_leg_idx jumping
        # straight to "exhausted" after reaching the first corner waypoint.
        self.pos = np.clip(self.pos + step_vec, BOUNDS[0], BOUNDS[1])
        return reached_final


def build_base_marker():
    """A visible marker at ROVER_START -- a landing-pad disc the rover
    spawns on, plus a small pole+flag just outside it so it doesn't clip
    through the Husky model. Purely cosmetic (mass=0, no collision).
    """
    pad_vis = p.createVisualShape(p.GEOM_CYLINDER, radius=1.2, length=0.08, rgbaColor=[0.9, 0.85, 0.2, 1.0])
    p.createMultiBody(baseMass=0, baseVisualShapeIndex=pad_vis, basePosition=[ROVER_START[0], ROVER_START[1], 0.04])

    pole_pos = [ROVER_START[0] + 1.4, ROVER_START[1], 0.6]
    pole_vis = p.createVisualShape(p.GEOM_CYLINDER, radius=0.04, length=1.2, rgbaColor=[0.3, 0.3, 0.3, 1.0])
    p.createMultiBody(baseMass=0, baseVisualShapeIndex=pole_vis, basePosition=pole_pos)

    flag_vis = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.25, 0.02, 0.15], rgbaColor=[0.85, 0.15, 0.15, 1.0])
    p.createMultiBody(
        baseMass=0, baseVisualShapeIndex=flag_vis,
        basePosition=[pole_pos[0] + 0.25, pole_pos[1], 1.1],
    )


def build_world():
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    plane_id = p.loadURDF("plane100.urdf")  # 100x100m tile, comfortably covers the 80x60m world
    grass_texture_id = p.loadTexture(GRASS_TEXTURE_PATH)
    p.changeVisualShape(plane_id, -1, textureUniqueId=grass_texture_id, rgbaColor=[1, 1, 1, 1])
    build_base_marker()

    for tree in TREES:
        trunk_col = p.createCollisionShape(p.GEOM_CYLINDER, radius=0.3, height=2.0)
        trunk_vis = p.createVisualShape(p.GEOM_CYLINDER, radius=0.3, length=2.0, rgbaColor=[0.4, 0.26, 0.13, 1.0])
        p.createMultiBody(
            baseMass=0, baseCollisionShapeIndex=trunk_col, baseVisualShapeIndex=trunk_vis,
            basePosition=[tree.center[0], tree.center[1], 1.0],
        )
        canopy_vis = p.createVisualShape(p.GEOM_SPHERE, radius=tree.radius_m, rgbaColor=[0.1, 0.55, 0.15, 0.9])
        p.createMultiBody(
            baseMass=0, baseVisualShapeIndex=canopy_vis,
            basePosition=[tree.center[0], tree.center[1], 2.0 + tree.radius_m * 0.5],
        )

    rock_rng = np.random.default_rng(OBSTACLE_FIELD_SEED + 1)  # separate stream, only for cosmetic rock variety
    for rock in ROCKS:
        half_extents = [rock.radius_m * s for s in rock_rng.uniform(0.7, 1.0, size=3)]
        half_extents[2] *= 0.6  # rocks are squatter than they are wide
        shade = rock_rng.uniform(0.35, 0.55)
        rock_col = p.createCollisionShape(p.GEOM_BOX, halfExtents=half_extents)
        rock_vis = p.createVisualShape(p.GEOM_BOX, halfExtents=half_extents, rgbaColor=[shade, shade * 0.95, shade * 0.85, 1.0])
        yaw = rock_rng.uniform(0, 2 * np.pi)
        p.createMultiBody(
            baseMass=0, baseCollisionShapeIndex=rock_col, baseVisualShapeIndex=rock_vis,
            basePosition=[rock.center[0], rock.center[1], half_extents[2]],
            baseOrientation=p.getQuaternionFromEuler([0, 0, yaw]),
        )

    # Static body (mass=0) -- position is set directly each frame from
    # arrow-key input in run_live, not driven by physics/collision. No
    # collision shape either, same as the sphere placeholder it replaced --
    # visual-only, position tracked in Python, not physics.
    pet_vis = p.createVisualShape(p.GEOM_MESH, fileName=DOG_OBJ_PATH, meshScale=[DOG_MODEL_SCALE] * 3)
    pet_id = p.createMultiBody(
        baseMass=0, baseVisualShapeIndex=pet_vis,
        basePosition=[INITIAL_PET_POS[0], INITIAL_PET_POS[1], PET_GROUND_Z],
    )

    # Ground marker under the dog -- from the satellite view's ~80m
    # overhead altitude, the dog mesh's actual top-down silhouette (its
    # back, only ~0.3m wide) is essentially invisible. This flat disc
    # tracks the pet's position the same way the mesh does (see
    # set_pet_pose) and gives it a legible, unmistakable "you are here"
    # footprint from directly above, without changing the model itself
    # (which is already sized for the 3rd-person/onboard views).
    pet_marker_vis = p.createVisualShape(p.GEOM_CYLINDER, radius=0.5, length=0.06, rgbaColor=[0.95, 0.1, 0.75, 0.9])
    pet_marker_id = p.createMultiBody(
        baseMass=0, baseVisualShapeIndex=pet_marker_vis,
        basePosition=[INITIAL_PET_POS[0], INITIAL_PET_POS[1], 0.03],
    )

    husky = p.loadURDF("husky/husky.urdf", basePosition=[ROVER_START[0], ROVER_START[1], HUSKY_SPAWN_Z])
    return husky, pet_id, pet_marker_id


def set_pet_pose(pet_id, pet_marker_id, pos):
    p.resetBasePositionAndOrientation(pet_id, [pos[0], pos[1], PET_GROUND_Z], [0, 0, 0, 1])
    p.resetBasePositionAndOrientation(pet_marker_id, [pos[0], pos[1], 0.03], [0, 0, 0, 1])


def render_onboard_camera(rover_pos, heading_deg, pan_deg=0.0, tilt_deg=0.0):
    """Render one frame from the rover's own onboard camera position. The
    camera mount stays fixed to the rover's body (forward-offset from its
    center), but `pan_deg`/`tilt_deg` swivel the look direction relative to
    the rover's heading -- independent of which way the rover is driving,
    like panning/tilting a camera on a mount rather than turning the rover
    itself. Returns a BGR uint8 array (OpenCV's expected channel order).
    """
    heading_rad = np.radians(heading_deg)
    forward = np.array([np.sin(heading_rad), np.cos(heading_rad), 0.0])
    eye = np.array([rover_pos[0], rover_pos[1], HUSKY_SPAWN_Z + ONBOARD_CAM_HEIGHT_ABOVE_BASE])
    eye = eye + forward * ONBOARD_CAM_FORWARD_OFFSET_M

    look_yaw_rad = heading_rad + np.radians(pan_deg)
    tilt_rad = np.radians(tilt_deg)
    look_dir = np.array([
        np.sin(look_yaw_rad) * np.cos(tilt_rad),
        np.cos(look_yaw_rad) * np.cos(tilt_rad),
        np.sin(tilt_rad),
    ])
    target = eye + look_dir * 5.0

    view_matrix = p.computeViewMatrix(cameraEyePosition=eye, cameraTargetPosition=target, cameraUpVector=[0, 0, 1])
    proj_matrix = p.computeProjectionMatrixFOV(
        fov=ONBOARD_CAM_FOV_DEG, aspect=ONBOARD_CAM_WIDTH / ONBOARD_CAM_HEIGHT,
        nearVal=ONBOARD_CAM_NEAR, farVal=ONBOARD_CAM_FAR,
    )
    # ER_TINY_RENDERER (software) rather than ER_BULLET_HARDWARE_OPENGL --
    # the hardware renderer returned None mid-session (crashing the whole
    # live demo) right when several new bodies were being created in the
    # same frame, likely a transient GPU/driver hiccup, and measured even
    # slower than TinyRenderer on this larger/denser environment anyway
    # (~250ms vs ~115-180ms) -- not a viable alternative here. Both
    # renderers' cost on this scene comes from its complexity (69 extra
    # obstacle bodies, a 36k-vertex dog mesh), not output resolution --
    # shrinking ONBOARD_CAM_WIDTH/HEIGHT barely helped (172ms at 424x240
    # vs 114ms at 128x96). Since neither renderer is fast enough to call
    # every simulation step without stalling keyboard responsiveness, the
    # real fix is in run_live: only call this every few steps, not every
    # one (see ONBOARD_RENDER_EVERY_N_STEPS).
    result = p.getCameraImage(
        ONBOARD_CAM_WIDTH, ONBOARD_CAM_HEIGHT, viewMatrix=view_matrix, projectionMatrix=proj_matrix,
        renderer=p.ER_TINY_RENDERER,
    )
    if result is None:
        return np.zeros((ONBOARD_CAM_HEIGHT, ONBOARD_CAM_WIDTH, 3), dtype=np.uint8)
    _, _, rgb, _, _ = result
    rgb = np.reshape(rgb, (ONBOARD_CAM_HEIGHT, ONBOARD_CAM_WIDTH, 4))[:, :, :3].astype(np.uint8)
    return rgb[:, :, ::-1]  # RGB -> BGR for cv2


def render_satellite_view():
    """Render a fixed top-down view spanning the whole BOUNDS area, like a
    satellite/GPS map. Unlike the onboard and 3rd-person cameras, this
    doesn't track the rover -- it stays framed on the whole mission area
    so overall search coverage and rover/pet position are visible at a
    glance. It's a real render of the actual scene (same approach as
    render_onboard_camera), not a separate schematic, so trail markers
    (yellow while sweeping, blue while approaching -- see
    TRAIL_COLOR_SEARCH/TRAIL_COLOR_APPROACH) and the drawn planned-path
    markers show up here automatically since they're real pybullet bodies.
    """
    view_matrix = p.computeViewMatrixFromYawPitchRoll(
        cameraTargetPosition=[SATELLITE_CENTER[0], SATELLITE_CENTER[1], 0.0],
        distance=SATELLITE_CAM_HEIGHT_M, yaw=0, pitch=-89.9, roll=0, upAxisIndex=2,
    )
    proj_matrix = p.computeProjectionMatrixFOV(
        fov=SATELLITE_CAM_FOV_DEG, aspect=SATELLITE_CAM_WIDTH / SATELLITE_CAM_HEIGHT,
        nearVal=SATELLITE_CAM_NEAR, farVal=SATELLITE_CAM_FAR,
    )
    result = p.getCameraImage(
        SATELLITE_CAM_WIDTH, SATELLITE_CAM_HEIGHT, viewMatrix=view_matrix, projectionMatrix=proj_matrix,
        renderer=p.ER_TINY_RENDERER,
    )
    if result is None:
        return np.zeros((SATELLITE_CAM_HEIGHT, SATELLITE_CAM_WIDTH, 3), dtype=np.uint8)
    _, _, rgb, _, _ = result
    rgb = np.reshape(rgb, (SATELLITE_CAM_HEIGHT, SATELLITE_CAM_WIDTH, 4))[:, :, :3].astype(np.uint8)
    return rgb[:, :, ::-1]  # RGB -> BGR for cv2


def draw_planned_path(path):
    marker_vis = p.createVisualShape(p.GEOM_CYLINDER, radius=0.08, length=0.05, rgbaColor=[1.0, 0.8, 0.0, 0.8])
    return [
        p.createMultiBody(baseMass=0, baseVisualShapeIndex=marker_vis, basePosition=[e, n, 0.03])
        for e, n in path
    ]


TRAIL_COLOR_SEARCH = [0.95, 0.85, 0.2, 0.85]  # yellow -- autonomous sweep coverage
TRAIL_COLOR_APPROACH = [0.1, 0.3, 0.9, 0.9]  # blue -- route to the pet, unchanged from before


def drop_trail_marker(pos, color=TRAIL_COLOR_APPROACH):
    marker_vis = p.createVisualShape(p.GEOM_SPHERE, radius=0.06, rgbaColor=color)
    return p.createMultiBody(baseMass=0, baseVisualShapeIndex=marker_vis, basePosition=[pos[0], pos[1], 0.1])


def set_husky_pose(husky, pos, heading_deg):
    heading_rad = np.radians(heading_deg)
    forward = np.array([np.sin(heading_rad), np.cos(heading_rad)])
    yaw = np.arctan2(forward[1], forward[0])
    quat = p.getQuaternionFromEuler([0, 0, yaw])
    p.resetBasePositionAndOrientation(husky, [pos[0], pos[1], HUSKY_SPAWN_Z], quat)


def apply_manual_command(sim, command):
    """Apply one step of a sticky manual-drive command (FORWARD/BACKWARD/
    STOP only -- see apply_manual_turn for LEFT/RIGHT) directly to
    sim.pos, bypassing the FSM/autonomous path-following entirely -- a
    raw teleop override, same spirit as the pet's own arrow-key override
    in PetWanderer. Called instead of sim.step() for as long as manual
    teleop is active (see run_live).
    """
    if command in ("FORWARD", "BACKWARD"):
        heading_rad = np.radians(sim.heading_deg)
        step_vec = MANUAL_MOVE_SPEED_MPS * DT * np.array([np.sin(heading_rad), np.cos(heading_rad)])
        if command == "BACKWARD":
            step_vec = -step_vec
        sim.pos = np.clip(sim.pos + step_vec, BOUNDS[0], BOUNDS[1])
    # STOP: no movement, just don't advance sim.pos.


def apply_manual_turn(sim, command):
    """Apply a single bounded turn (MANUAL_TURN_STEP_DEG) -- one-shot,
    not sticky. See MANUAL_TURN_STEP_DEG for why LEFT/RIGHT work
    differently from FORWARD/BACKWARD/STOP here.
    """
    if command == "LEFT":
        sim.heading_deg = wrap_to_180(sim.heading_deg - MANUAL_TURN_STEP_DEG)
    elif command == "RIGHT":
        sim.heading_deg = wrap_to_180(sim.heading_deg + MANUAL_TURN_STEP_DEG)


def _status_label(sim, manual_active=False):
    if manual_active:
        return "MANUAL OVERRIDE ACTIVE -- dashboard controls the rover, R resets, WASD/Z/X/IJKL camera"
    if sim.manual_return_active:
        return "RETURNING HOME (manual) -- R resets, WASD/Z/X/IJKL camera"
    state_name = sim.fsm.state.name
    if state_name == "SEARCHING" and sim.search_exhausted:
        return "SEARCH AREA FULLY COVERED, IDLE -- SPACE still triggers, R resets, WASD/Z/X/IJKL camera"
    if state_name == "REPORTING" and sim.report_message:
        return f"{sim.report_message} -- R resets, WASD/Z/X/IJKL camera"
    if state_name == "RETURNING" and sim.pet_rescued:
        return "MISSION COMPLETE -- returning to base -- R resets, WASD/Z/X/IJKL camera"
    return {
        "SEARCHING": "AUTONOMOUSLY SEARCHING -- pet wanders, arrows override it, SPACE triggers early, R resets, WASD/Z/X/IJKL camera",
        "APPROACHING": "APPROACHING pet -- R resets, WASD/Z/X/IJKL camera",
        "COMFORTING": "FOUND THE PET! -- R to reset, WASD/Z/X/IJKL camera",
        "DELIVERING": "DELIVERING WATER TO THE PET -- R resets, WASD/Z/X/IJKL camera",
        "REPORTING": "PREPARING REPORT -- R resets, WASD/Z/X/IJKL camera",
        "RETURNING": "RETURNING TO BASE -- R resets, WASD/Z/X/IJKL camera",
    }.get(state_name, state_name)


def run_live(sim, husky, pet_id, pet_marker_id, dashboard_url=None):
    import time

    import cv2

    cv2.namedWindow(ONBOARD_CAM_WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
    cv2.namedWindow(SATELLITE_VIEW_WINDOW_NAME, cv2.WINDOW_AUTOSIZE)

    dashboard_sio = connect_dashboard(dashboard_url) if dashboard_url else None
    dashboard_last_pos = None
    # Seeded from the sim's actual starting state (SEARCHING) rather than
    # None, so the very first state-change check doesn't fire a spurious
    # "State changed: None -> SEARCHING" event -- the dashboard's own UI
    # already defaults to showing SEARCHING as active.
    dashboard_last_state = sim.fsm.state.name

    # Detection runs server-side (in the dashboard's own process, on
    # frames we send it -- see app.py's handle_onboard_frame_from_sim),
    # not here. Confirmed via direct testing that running YOLO inference
    # in this process crashes (segfault) as soon as a real cv2 window is
    # showing frames -- specific to cv2.imshow + torch in the same
    # process on this machine, unrelated to pybullet. The dashboard
    # broadcasts detection_update back to every connected client
    # (browsers and this sim client both), which detection_state below
    # picks up to decide on auto-triggering AND (once APPROACHING) on
    # camera-based steering -- see VISUAL_SERVO_FRESHNESS_S below.
    detection_state = {
        "latest": {"detected": False, "animal": None, "confidence": 0.0, "inference_ms": 0.0},
        "consecutive": 0,
        "latest_time": 0.0,
    }

    if dashboard_sio is not None:
        @dashboard_sio.on("detection_update")
        def _on_dashboard_detection(data, _state=detection_state):
            _state["latest"] = data
            _state["latest_time"] = time.time()
            if data.get("detected") and data.get("confidence", 0) >= AUTO_TRIGGER_MIN_CONFIDENCE:
                _state["consecutive"] += 1
            else:
                _state["consecutive"] = 0

    # Manual override (dashboard MANUAL OVERRIDE panel). The
    # dashboard_sio.on callback below runs on Socket.IO's own background
    # thread -- it only ever writes simple values into manual_control, it
    # never touches sim directly (same "flag + main thread acts on it"
    # pattern as detection_state above). RETURN_HOME is handled via
    # pending_return_home rather than calling sim.start_return_home()
    # from that thread directly, since that call does real work
    # (plan_path) and mutates sim.path/sim.pos -- better done
    # synchronously from the main loop, same reasoning.
    manual_control = {
        "teleop_active": False, "command": "STOP",
        "pending_return_home": False, "pending_turn": None,
    }
    # Only log/emit a mission_event when the command actually changes,
    # not every single 100ms step while a command is held sticky.
    manual_control_last_logged = {"command": None}

    if dashboard_sio is not None:
        @dashboard_sio.on("manual_command")
        def _on_manual_command(data, _state=manual_control):
            command = str(data.get("command", "")).upper()
            if command == "RETURN_HOME":
                _state["teleop_active"] = False
                _state["pending_return_home"] = True
            elif command == "EMERGENCY_STOP":
                _state["teleop_active"] = True
                _state["command"] = "STOP"
            elif command in MANUAL_TURN_COMMANDS:
                # Still engages teleop_active (turning has to pause
                # autonomous stepping too, or the very next autonomous
                # step recalculates heading from the planned path and
                # instantly overwrites the turn) but deliberately leaves
                # "command" (the sticky FORWARD/BACKWARD/STOP) untouched
                # -- so a LEFT/RIGHT click while already driving forward
                # curves the rover instead of cancelling the drive, same
                # as steering a real d-pad. pending_turn itself is
                # one-shot, applied once in the main loop below.
                _state["teleop_active"] = True
                _state["pending_turn"] = command
            elif command in MANUAL_COMMANDS:
                _state["teleop_active"] = True
                _state["command"] = command

    camera_yaw = CAMERA_YAW
    camera_pitch = CAMERA_PITCH
    camera_distance = CAMERA_DISTANCE
    onboard_pan_deg = 0.0
    onboard_tilt_deg = 0.0

    def apply_camera():
        p.resetDebugVisualizerCamera(
            cameraDistance=camera_distance, cameraYaw=camera_yaw, cameraPitch=camera_pitch,
            cameraTargetPosition=[sim.pos[0], sim.pos[1], CAMERA_LOOK_AT_Z],
        )

    apply_camera()
    status_text_id = p.addUserDebugText(
        _status_label(sim, manual_control["teleop_active"]), STATUS_TEXT_POS, textColorRGB=[1, 1, 1], textSize=1.5,
    )
    pet_wanderer = PetWanderer(INITIAL_PET_POS)
    pet_hidden = False  # edge-triggered on sim.pet_rescued, see the after-finding sequence
    marker_ids = []
    path_drawn = False
    step_i = 0
    fail_message_id = None
    fail_message_expire_step = -1
    onboard_frame = render_onboard_camera(sim.pos, sim.heading_deg, onboard_pan_deg, onboard_tilt_deg)
    satellite_frame = render_satellite_view()

    print("Live window running.")
    print("  - Rover autonomously sweeps the field until the pet is found or SPACE is pressed.")
    print("  - Pet wanders on its own around the search area while SEARCHING.")
    print("  - Arrow keys override the pet's wandering and move it manually while held.")
    print("  - SPACE interrupts the search early and sends the rover straight to the pet.")
    print("  - R resets everything (rover, pet, mission state, and the search) at any time.")
    print("  - WASD orbits/tilts the 3rd-person camera, Z/X zooms in/out (tracks the rover).")
    print(f"  - '{ONBOARD_CAM_WINDOW_NAME}' window shows the rover's onboard camera feed.")
    print("  - IJKL pans/tilts the onboard camera itself, independent of the rover's heading.")
    print(f"  - '{SATELLITE_VIEW_WINDOW_NAME}' window shows a fixed overhead view of the whole mission area.")
    print("  - Ctrl+C to exit.")
    # Manual rising-edge detection off KEY_IS_DOWN instead of trusting
    # p.KEY_WAS_TRIGGERED -- on this machine WAS_TRIGGERED appears to fire
    # on more than one frame per physical press (likely OS key-repeat
    # feeding back into pybullet's event queue), which made a reset
    # re-fire on the very next frame and silently undo a SPACE trigger.
    # KEY_IS_DOWN + our own previous-frame tracking is what the arrow-key
    # movement already relies on and is known to behave correctly here.
    reset_was_down = False
    space_was_down = False

    try:
        while p.isConnected():
            frame_start = time.time()
            events = p.getKeyboardEvents()

            if events.get(KEY_A, 0) & p.KEY_IS_DOWN:
                camera_yaw -= CAMERA_YAW_SPEED_DEG_PER_SEC * DT
            if events.get(KEY_D, 0) & p.KEY_IS_DOWN:
                camera_yaw += CAMERA_YAW_SPEED_DEG_PER_SEC * DT
            if events.get(KEY_W, 0) & p.KEY_IS_DOWN:
                camera_pitch = min(camera_pitch + CAMERA_PITCH_SPEED_DEG_PER_SEC * DT, CAMERA_PITCH_MAX)
            if events.get(KEY_S, 0) & p.KEY_IS_DOWN:
                camera_pitch = max(camera_pitch - CAMERA_PITCH_SPEED_DEG_PER_SEC * DT, CAMERA_PITCH_MIN)
            if events.get(KEY_ZOOM_IN, 0) & p.KEY_IS_DOWN:
                camera_distance = max(camera_distance - CAMERA_ZOOM_SPEED_MPS * DT, CAMERA_DISTANCE_MIN)
            if events.get(KEY_ZOOM_OUT, 0) & p.KEY_IS_DOWN:
                camera_distance = min(camera_distance + CAMERA_ZOOM_SPEED_MPS * DT, CAMERA_DISTANCE_MAX)

            if events.get(KEY_ONBOARD_PAN_LEFT, 0) & p.KEY_IS_DOWN:
                onboard_pan_deg = max(onboard_pan_deg - ONBOARD_PAN_SPEED_DEG_PER_SEC * DT, -ONBOARD_PAN_MAX_DEG)
            if events.get(KEY_ONBOARD_PAN_RIGHT, 0) & p.KEY_IS_DOWN:
                onboard_pan_deg = min(onboard_pan_deg + ONBOARD_PAN_SPEED_DEG_PER_SEC * DT, ONBOARD_PAN_MAX_DEG)
            if events.get(KEY_ONBOARD_TILT_UP, 0) & p.KEY_IS_DOWN:
                onboard_tilt_deg = min(onboard_tilt_deg + ONBOARD_TILT_SPEED_DEG_PER_SEC * DT, ONBOARD_TILT_MAX_DEG)
            if events.get(KEY_ONBOARD_TILT_DOWN, 0) & p.KEY_IS_DOWN:
                onboard_tilt_deg = max(onboard_tilt_deg - ONBOARD_TILT_SPEED_DEG_PER_SEC * DT, ONBOARD_TILT_MIN_DEG)

            reset_down = bool(events.get(RESET_KEY, 0) & p.KEY_IS_DOWN)
            if reset_down and not reset_was_down:
                for m in marker_ids:
                    p.removeBody(m)
                marker_ids = []
                path_drawn = False
                sim = PetRescueSim()
                pet_wanderer = PetWanderer(INITIAL_PET_POS)
                pet_hidden = False
                set_pet_pose(pet_id, pet_marker_id, pet_wanderer.pos)
                set_husky_pose(husky, sim.pos, sim.heading_deg)
                if fail_message_id is not None:
                    p.removeUserDebugItem(fail_message_id)
                    fail_message_id = None
                # Reset the dashboard bridge's own tracking too, so a
                # post-reset speed reading isn't computed against a
                # position from before the reset, and so mission_event
                # correctly announces the fresh SEARCHING state.
                dashboard_last_pos = None
                dashboard_last_state = sim.fsm.state.name
                detection_state["consecutive"] = 0
                detection_state["latest"] = {"detected": False, "animal": None, "confidence": 0.0, "inference_ms": 0.0}
                manual_control["teleop_active"] = False
                manual_control["command"] = "STOP"
                manual_control["pending_return_home"] = False
                manual_control["pending_turn"] = None
                manual_control_last_logged["command"] = None
                if dashboard_sio is not None:
                    try:
                        dashboard_sio.emit("mission_event", {"message": "Mission reset."})
                        dashboard_sio.emit("mission_update", {"state": sim.fsm.state.name})
                    except Exception as e:
                        print(f"Dashboard emit failed ({e}) -- continuing without it")
                        dashboard_sio = None
            reset_was_down = reset_down

            if sim.fsm.state.name == "SEARCHING":
                move = np.zeros(2)
                if events.get(p.B3G_UP_ARROW, 0) & p.KEY_IS_DOWN:
                    move[1] += 1
                if events.get(p.B3G_DOWN_ARROW, 0) & p.KEY_IS_DOWN:
                    move[1] -= 1
                if events.get(p.B3G_RIGHT_ARROW, 0) & p.KEY_IS_DOWN:
                    move[0] += 1
                if events.get(p.B3G_LEFT_ARROW, 0) & p.KEY_IS_DOWN:
                    move[0] -= 1
                if np.any(move):
                    # Manual override -- cancels the current wander path so
                    # the next release picks a fresh target from wherever
                    # the pet was left, instead of resuming a stale route.
                    # Clipped to SEARCH_AREA_BOUNDS (not the full BOUNDS)
                    # so a manual move can never leave the pet somewhere
                    # PetWanderer's own planning (also SEARCH_AREA_BOUNDS)
                    # would immediately fail to route from once released.
                    pet_wanderer.cancel()
                    pet_wanderer.pos = np.clip(
                        pet_wanderer.pos + move * PET_MOVE_SPEED_MPS * DT, SEARCH_AREA_BOUNDS[0], SEARCH_AREA_BOUNDS[1]
                    )
                else:
                    pet_wanderer.step(DT)
                set_pet_pose(pet_id, pet_marker_id, pet_wanderer.pos)

            # Checked every frame regardless of state (not just while
            # SEARCHING) so a press while already APPROACHING/COMFORTING
            # -- e.g. an earlier press succeeded without being noticed --
            # is at least logged instead of silently doing nothing.
            space_down = bool(events.get(SPACEBAR, 0) & p.KEY_IS_DOWN)
            if space_down and not space_was_down:
                if sim.fsm.state.name == "SEARCHING":
                    ok, message = sim.trigger_pet_sound(pet_wanderer.pos)
                    if ok:
                        # SPACE hands control back to the autonomous
                        # approach -- without this, the FSM would move to
                        # APPROACHING but the loop below would keep
                        # applying manual commands instead of following
                        # the planned path to the pet.
                        manual_control["teleop_active"] = False
                    if not ok and message:
                        if fail_message_id is not None:
                            p.removeUserDebugItem(fail_message_id)
                        fail_message_id = p.addUserDebugText(
                            message, FAIL_MESSAGE_POS, textColorRGB=[1, 0.2, 0.2], textSize=1.5,
                        )
                        fail_message_expire_step = step_i + FAIL_MESSAGE_DURATION_STEPS
                else:
                    print(f"SPACE pressed but FSM is already {sim.fsm.state.name}, not SEARCHING -- ignored (press R to reset)")
            space_was_down = space_down

            if fail_message_id is not None and step_i >= fail_message_expire_step:
                p.removeUserDebugItem(fail_message_id)
                fail_message_id = None

            if sim.fsm.state.name == "APPROACHING" and not path_drawn:
                marker_ids.extend(draw_planned_path(sim.path))
                path_drawn = True

            if manual_control["pending_return_home"]:
                manual_control["pending_return_home"] = False
                ok, message = sim.start_return_home()
                print(f"RETURN_HOME {'started' if ok else 'failed: ' + str(message)}")
                if dashboard_sio is not None:
                    try:
                        dashboard_sio.emit("mission_event", {
                            "message": "Returning home." if ok else f"RETURN_HOME failed: {message}",
                        })
                    except Exception as e:
                        print(f"Dashboard emit failed ({e}) -- continuing without it")
                        dashboard_sio = None

            if manual_control["pending_turn"] is not None:
                turn_command = manual_control["pending_turn"]
                manual_control["pending_turn"] = None
                print(f"Manual override: {turn_command}")
                if dashboard_sio is not None:
                    try:
                        dashboard_sio.emit("mission_event", {"message": f"Manual override: {turn_command}"})
                    except Exception as e:
                        print(f"Dashboard emit failed ({e}) -- continuing without it")
                        dashboard_sio = None
                apply_manual_turn(sim, turn_command)

            if manual_control["teleop_active"]:
                if manual_control["command"] != manual_control_last_logged["command"]:
                    manual_control_last_logged["command"] = manual_control["command"]
                    print(f"Manual override: {manual_control['command']}")
                    if dashboard_sio is not None:
                        try:
                            dashboard_sio.emit("mission_event", {"message": f"Manual override: {manual_control['command']}"})
                        except Exception as e:
                            print(f"Dashboard emit failed ({e}) -- continuing without it")
                            dashboard_sio = None
                apply_manual_command(sim, manual_control["command"])
            else:
                manual_control_last_logged["command"] = None
                visual_bearing_deg = None
                if sim.fsm.state.name == "APPROACHING":
                    latest = detection_state["latest"]
                    fresh = (time.time() - detection_state["latest_time"]) < VISUAL_SERVO_FRESHNESS_S
                    if fresh and latest.get("detected") and latest.get("offset_x_px") is not None:
                        detection = Detection(
                            offset_x_px=latest["offset_x_px"],
                            bbox_width_px=latest["bbox_width_px"],
                            bbox_height_px=latest["bbox_height_px"],
                            image_width_px=latest["image_width_px"],
                            image_height_px=latest["image_height_px"],
                        )
                        # + onboard_pan_deg: if the onboard camera has
                        # been panned away from straight-ahead (IJKL),
                        # the detection's pixel offset is relative to
                        # that panned view, not the rover's own heading
                        # -- has to be added in or the rover would steer
                        # toward the wrong bearing whenever panned.
                        visual_bearing_deg = compute_target_bearing(
                            sim.heading_deg + onboard_pan_deg, detection, ONBOARD_CAM_FOV_DEG,
                        )
                sim.step(visual_bearing_deg)
            set_husky_pose(husky, sim.pos, sim.heading_deg)
            if sim.pet_rescued and not pet_hidden:
                pet_hidden = True
                set_pet_pose(pet_id, pet_marker_id, PET_HIDDEN_POS)
            if step_i % TRAIL_MARKER_EVERY_N_STEPS == 0:
                if sim.fsm.state.name == "APPROACHING":
                    marker_ids.append(drop_trail_marker(sim.pos, TRAIL_COLOR_APPROACH))
                elif sim.fsm.state.name == "SEARCHING" and not sim.search_exhausted:
                    marker_ids.append(drop_trail_marker(sim.pos, TRAIL_COLOR_SEARCH))

            if dashboard_sio is not None:
                # State-change events fire immediately (not throttled) so
                # the dashboard reacts the same instant SPACE is pressed,
                # not up to a second late.
                if sim.fsm.state.name != dashboard_last_state:
                    try:
                        # REPORTING -> RETURNING carries the real report
                        # message (pet's coordinates) instead of a
                        # static/generic transition string.
                        override = sim.report_message if (
                            dashboard_last_state == "REPORTING" and sim.fsm.state.name == "RETURNING"
                        ) else None
                        emit_dashboard_event(dashboard_sio, dashboard_last_state, sim.fsm.state.name, override)
                    except Exception as e:
                        print(f"Dashboard emit failed ({e}) -- continuing without it")
                        dashboard_sio = None
                    dashboard_last_state = sim.fsm.state.name
                if dashboard_sio is not None and step_i % DASHBOARD_EMIT_EVERY_N_STEPS == 0:
                    if dashboard_last_pos is not None:
                        elapsed_sim_time = DASHBOARD_EMIT_EVERY_N_STEPS * DT
                        speed = np.linalg.norm(sim.pos - dashboard_last_pos) / elapsed_sim_time
                    else:
                        speed = 0.0
                    dashboard_last_pos = sim.pos.copy()
                    try:
                        latest = detection_state["latest"]
                        fusion_confidence = latest["confidence"] if latest["detected"] else 0.0
                        emit_dashboard_telemetry(dashboard_sio, sim, speed, fusion_confidence)
                    except Exception as e:
                        print(f"Dashboard emit failed ({e}) -- continuing without it")
                        dashboard_sio = None

            # Re-applied every frame (not just on camera_changed) since the
            # look-at target tracks the rover's live position as it moves.
            apply_camera()

            p.removeUserDebugItem(status_text_id)
            status_text_id = p.addUserDebugText(
                _status_label(sim, manual_control["teleop_active"]), STATUS_TEXT_POS, textColorRGB=[1, 1, 1], textSize=1.5,
            )

            # Expensive (~115-180ms on this scene) regardless of renderer --
            # only re-rendered every Nth step so it doesn't stall keyboard
            # responsiveness in between; the window just keeps showing the
            # last frame otherwise. See ONBOARD_RENDER_EVERY_N_STEPS.
            if step_i % ONBOARD_RENDER_EVERY_N_STEPS == 0:
                onboard_frame = render_onboard_camera(sim.pos, sim.heading_deg, onboard_pan_deg, onboard_tilt_deg)
                if dashboard_sio is not None:
                    try:
                        emit_dashboard_frame(dashboard_sio, "onboard_frame", onboard_frame)
                    except Exception as e:
                        print(f"Dashboard emit failed ({e}) -- continuing without it")
                        dashboard_sio = None

                if sim.fsm.state.name == "SEARCHING" and detection_state["consecutive"] >= AUTO_TRIGGER_CONSECUTIVE_DETECTIONS:
                    detection_state["consecutive"] = 0
                    latest = detection_state["latest"]
                    print(
                        f"YOLO detected {latest['animal']} at {latest['confidence']}% confidence for "
                        f"{AUTO_TRIGGER_CONSECUTIVE_DETECTIONS} frames -- auto-triggering approach."
                    )
                    sim.trigger_pet_sound(pet_wanderer.pos)
                    manual_control["teleop_active"] = False  # hand control back to the autonomous approach, see the SPACE handler's identical fix above
                elif sim.fsm.state.name != "SEARCHING":
                    # Not SEARCHING (already APPROACHING/COMFORTING) --
                    # don't let a stale detection streak from before the
                    # last trigger carry over into the next search.
                    detection_state["consecutive"] = 0
            cv2.imshow(ONBOARD_CAM_WINDOW_NAME, onboard_frame)
            if step_i % SATELLITE_RENDER_EVERY_N_STEPS == 0:
                satellite_frame = render_satellite_view()
            cv2.imshow(SATELLITE_VIEW_WINDOW_NAME, satellite_frame)
            cv2.waitKey(1)

            p.stepSimulation()
            elapsed = time.time() - frame_start
            time.sleep(max(0.0, DT - elapsed))
            step_i += 1
    except KeyboardInterrupt:
        pass
    except p.error:
        # Window was closed by the user -- not a real failure, just the
        # signal to stop the loop instead of crashing with a traceback.
        pass
    finally:
        cv2.destroyAllWindows()
        if dashboard_sio is not None:
            try:
                dashboard_sio.disconnect()
            except Exception:
                pass


def run_headless_to_gif(sim, husky, pet_id, save_path, max_steps):
    # Tracks the rover's live position each frame, same as run_live's camera
    # -- a static wide shot doesn't work well at this environment's scale
    # (80x60m), since the rover/pet would be tiny specks from far enough
    # away to see the whole field in one static frame.
    width, height = 960, 540
    proj_matrix = p.computeProjectionMatrixFOV(fov=55, aspect=width / height, nearVal=0.1, farVal=100.0)

    def capture():
        view_matrix = p.computeViewMatrixFromYawPitchRoll(
            cameraTargetPosition=[sim.pos[0], sim.pos[1], CAMERA_LOOK_AT_Z], distance=CAMERA_DISTANCE,
            yaw=CAMERA_YAW, pitch=CAMERA_PITCH, roll=0, upAxisIndex=2,
        )
        _, _, rgb, _, _ = p.getCameraImage(
            width, height, viewMatrix=view_matrix, projectionMatrix=proj_matrix, renderer=p.ER_TINY_RENDERER,
        )
        return np.reshape(rgb, (height, width, 4))[:, :, :3]

    frames = []
    path_drawn = False

    for i in range(max_steps):
        if sim.fsm.state.name == "SEARCHING" and i == AUTO_TRIGGER_AFTER_STEPS:
            sim.trigger_pet_sound(INITIAL_PET_POS)

        if sim.fsm.state.name == "APPROACHING" and not path_drawn:
            draw_planned_path(sim.path)
            path_drawn = True

        sim.step()
        set_husky_pose(husky, sim.pos, sim.heading_deg)
        if i % TRAIL_MARKER_EVERY_N_STEPS == 0:
            if sim.fsm.state.name == "APPROACHING":
                drop_trail_marker(sim.pos, TRAIL_COLOR_APPROACH)
            elif sim.fsm.state.name == "SEARCHING" and not sim.search_exhausted:
                drop_trail_marker(sim.pos, TRAIL_COLOR_SEARCH)

        frames.append(capture())

        if sim.done:
            for _ in range(15):
                frames.append(capture())
            break

    print(f"Final FSM state: {sim.fsm.state.name}, pos: {sim.pos}")

    if save_path.lower().endswith(".gif"):
        from PIL import Image
        images = [Image.fromarray(f, mode="RGB") for f in frames]
        images[0].save(save_path, save_all=True, append_images=images[1:], duration=40, loop=0, optimize=True)
    else:
        # MP4 by default -- GIF's 256-colors-per-frame palette compresses
        # this content (continuous camera motion over a lit, textured 3D
        # scene) very poorly: a ~160-frame GIF of this environment came out
        # to 30-55MB. MP4 (via cv2's built-in FFMPEG, no separate ffmpeg
        # binary needed) is both far smaller and higher quality for this.
        import cv2
        writer = cv2.VideoWriter(save_path, cv2.VideoWriter_fourcc(*"mp4v"), 25, (width, height))
        for frame in frames:
            writer.write(frame[:, :, ::-1])  # RGB -> BGR for cv2
        writer.release()
    print(f"Saved animation to {save_path}")


def run(save_path=None, live=False, max_steps=1500, dashboard_url=None):
    p.connect(p.GUI if live else p.DIRECT)
    p.setGravity(0, 0, -9.8)
    if live:
        # The GUI's own built-in RGB/depth/segmentation preview panel
        # mirrors whatever image getCameraImage() last captured -- with
        # both the onboard and satellite feeds calling it, that panel
        # flickered between the two every render cycle. Disabled since
        # both feeds already have their own dedicated cv2 windows.
        p.configureDebugVisualizer(p.COV_ENABLE_RGB_BUFFER_PREVIEW, 0)
        p.configureDebugVisualizer(p.COV_ENABLE_DEPTH_BUFFER_PREVIEW, 0)
        p.configureDebugVisualizer(p.COV_ENABLE_SEGMENTATION_MARK_PREVIEW, 0)

    sim = PetRescueSim()
    husky, pet_id, pet_marker_id = build_world()

    if live:
        run_live(sim, husky, pet_id, pet_marker_id, dashboard_url=dashboard_url)
    else:
        run_headless_to_gif(sim, husky, pet_id, save_path, max_steps)

    if p.isConnected():
        p.disconnect()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", action="store_true", help="open a live GUI window instead of rendering headless")
    parser.add_argument("--save", metavar="PATH", help="save animation to PATH (e.g. a .gif)")
    parser.add_argument(
        "--dashboard-url", metavar="URL", default=None,
        help="connect to the paws-dashboard Flask-SocketIO server and stream real telemetry to it (--live only), e.g. http://127.0.0.1:5001",
    )
    args = parser.parse_args()
    if not args.live and not args.save:
        parser.error("pass --live for a GUI window or --save PATH to render a GIF")
    if args.dashboard_url and not args.live:
        parser.error("--dashboard-url only applies to --live")
    run(save_path=args.save, live=args.live, dashboard_url=args.dashboard_url)
