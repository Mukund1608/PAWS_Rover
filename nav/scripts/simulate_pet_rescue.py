"""Interactive demo: a rover waits in a large field scattered with trees and
rocks until it "hears" a pet (you press SPACE), then plans the best path
around the obstacle field and autonomously drives to find it. In --live
mode, use the arrow keys to move the pet to wherever you want before
triggering -- the rover reads the pet's current position at trigger time,
so moving it to different spots demonstrates the path planner adapting to
different cases in one session. Press R at any time to fully reset (rover,
pet, and mission state all back to their starting positions) without
restarting the script.

The camera is keyboard-controlled (WASD to orbit/tilt, Z/X to zoom) and
automatically tracks the rover's position, rather than relying on
mouse/trackpad drag -- this replaces the native mouse-orbit control (the
script re-asserts its own tracked camera pose every frame, so mouse drags
get overridden), by request since mouse/trackpad control wasn't reliable.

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

Live, interactive (arrow keys move the pet, SPACE triggers, R resets,
WASD/Z/X control the camera, IJKL pans/tilts the onboard camera):

    conda run -n paws_sim3d python scripts/simulate_pet_rescue.py --live

Save a video instead (headless -- auto-triggers the sound after ~1s since
there's no real keyboard in headless mode, using the pet's initial spawn
position). MP4 by default -- GIF compresses this environment's grass
texture and lighting very poorly (30-55MB for one run); pass a .gif path
if you specifically need one anyway:

    conda run -n paws_sim3d python scripts/simulate_pet_rescue.py --save scripts/pet_rescue_demo.mp4
"""

import argparse
import os
import subprocess
import sys

import numpy as np
import pybullet as p
import pybullet_data

NAV_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, NAV_DIR)
sys.stdout.reconfigure(line_buffering=True)  # so prints show up immediately even when piped (e.g. through grep)

from paws_nav.heading_controller import compute_motor_commands, wrap_to_180
from paws_nav.mission_fsm import MissionEvent, MissionFSM, Target
from paws_nav.path_planning import CircleObstacle, plan_path

BOUNDS = ((0.0, 0.0), (80.0, 60.0))
CELL_SIZE_M = 0.4  # coarser than the old 0.3m -- keeps the A* grid (~30k cells) fast at this larger scale
# ~Husky half-width + margin, but also needs to absorb how much the
# proportional heading controller cuts corners near waypoints at this
# speed -- 0.5m measured as low as -0.33m *actual* clearance to a tree's
# true radius (i.e. clipping through it) despite the *planned* path
# clearing it by ~0.5m. Empirically swept: 1.0m keeps actual driven
# clearance comfortably positive (~0.58m) across this obstacle field.
INFLATION_M = 1.0

ROVER_START = (5.0, 30.0)
INITIAL_PET_POS = (70.0, 30.0)  # far side of the field; movable in --live
PET_MOVE_SPEED_MPS = 4.0  # arrow-key move speed, in world (not camera-relative) ENU directions

# Procedurally generated obstacle field -- replaces the old fixed 3-tree
# layout so there's enough real obstacle density to stress-test the path
# planner. Fixed seed so the layout is reproducible run to run, not
# different every launch.
OBSTACLE_FIELD_SEED = 42
START_CLEAR_RADIUS_M = 6.0  # no obstacles placed within this radius of ROVER_START / INITIAL_PET_POS

NUM_TREES = 14
TREE_RADIUS_RANGE_M = (1.5, 2.8)
TREE_MIN_GAP_M = 1.0  # spacing trees keep from everything else

# Rocks are placed in tight clusters rather than scattered individually --
# a uniform sparse scatter didn't force any real avoidance behavior, since
# there was almost always a wide-open gap nearby. Clusters create genuine
# close-quarters obstacle fields the planner has to route through gaps in
# or go around entirely.
NUM_ROCK_CLUSTERS = 6
ROCKS_PER_CLUSTER = 7
CLUSTER_SPREAD_RADIUS_M = 3.0  # rocks scattered within this radius of a cluster center
CLUSTER_CENTER_MIN_GAP_M = 7.0  # keeps clusters visually/functionally distinct from each other
ROCK_RADIUS_RANGE_M = (0.4, 1.0)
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
        x = rng.uniform(BOUNDS[0][0] + 3.0, BOUNDS[1][0] - 3.0)
        y = rng.uniform(BOUNDS[0][1] + 3.0, BOUNDS[1][1] - 3.0)
        radius = rng.uniform(*TREE_RADIUS_RANGE_M)
        if not far_from_starts(x, y, radius) or clashes(x, y, radius, TREE_MIN_GAP_M):
            continue
        placed.append((x, y, radius))
        trees.append(CircleObstacle(center=(x, y), radius_m=radius))

    # Force a couple of clusters directly into the corridor between
    # ROVER_START and INITIAL_PET_POS (both at y=30) -- otherwise purely
    # random placement can land every cluster off to the side, and the
    # default straight-shot run never actually has to route around one.
    cluster_centers = [(25.0, 32.0), (48.0, 28.0)]
    attempts = 0
    while len(cluster_centers) < NUM_ROCK_CLUSTERS and attempts < NUM_ROCK_CLUSTERS * 300:
        attempts += 1
        cx = rng.uniform(BOUNDS[0][0] + 6.0, BOUNDS[1][0] - 6.0)
        cy = rng.uniform(BOUNDS[0][1] + 6.0, BOUNDS[1][1] - 6.0)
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
            if not (BOUNDS[0][0] < x < BOUNDS[1][0] and BOUNDS[0][1] < y < BOUNDS[1][1]):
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


def enu_bearing_deg(delta_east, delta_north):
    """Compass bearing (0=N, 90=E) of an ENU displacement -- same
    ENU-native convention used by the other sim scripts.
    """
    return np.degrees(np.arctan2(delta_east, delta_north)) % 360.0


def play_pet_sound():
    try:
        subprocess.Popen(["afplay", DOG_BARK_MP3])
    except (FileNotFoundError, OSError):
        pass
    print("*** WOOF WOOF *** (pet sound triggered)")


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

    def trigger_pet_sound(self, pet_pos):
        """Attempt to plan a path to `pet_pos` and start approaching.

        Returns (True, None) on success. Returns (False, message) -- and
        leaves the FSM in SEARCHING -- if `pet_pos` is unreachable, e.g.
        moved inside a tree or outside the bounds, so a live user can just
        move it somewhere valid and press SPACE again. The message is for
        on-screen display (run_live), since a live user watching the
        PyBullet window never sees stdout.
        """
        if self.fsm.state.name != "SEARCHING":
            return False, None

        try:
            path = plan_path(tuple(self.pos), tuple(pet_pos), BOUNDS, CELL_SIZE_M, OBSTACLES, INFLATION_M)
        except ValueError:
            return False, "Can't reach the pet from there -- move it and try again"

        play_pet_sound()
        self.fsm.handle_event(MissionEvent.TARGET_DETECTED, target=Target(label="pet", confidence=1.0))
        self.path = path
        self.goal = np.array(pet_pos, dtype=float)
        self.wp_idx = 1
        if len(self.path) > 1:
            self.heading_deg = enu_bearing_deg(*(self.path[1] - self.path[0]))
        return True, None

    def step(self):
        if self.fsm.state.name != "APPROACHING" or self.done:
            return

        # Check against the true goal every step, not just once we happen
        # to be chasing the final waypoint -- A*'s simplified path often
        # bunches its last couple of waypoints close together near the
        # goal, so by the time wp_idx reaches the last index the rover can
        # already be well inside the safe-stop radius. Checking the actual
        # goal distance directly avoids stopping right on top of the pet.
        if np.linalg.norm(self.goal - self.pos) <= SAFE_STOP_DISTANCE_M:
            self.fsm.handle_event(MissionEvent.TARGET_REACHED)  # -> COMFORTING
            self.done = True
            return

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
        should_advance = dist_to_current <= WAYPOINT_TOLERANCE_M
        if not should_advance and has_next:
            prev_wp = self.path[self.wp_idx - 1] if self.wp_idx > 0 else self.pos
            segment_dir = target_wp - prev_wp
            if np.dot(segment_dir, segment_dir) > 1e-9:
                should_advance = np.dot(self.pos - target_wp, segment_dir) > 0

        if should_advance and has_next:
            self.wp_idx += 1
            target_wp = self.path[self.wp_idx]
            delta = target_wp - self.pos

        target_bearing = enu_bearing_deg(delta[0], delta[1])
        left, right = compute_motor_commands(self.heading_deg, target_bearing, BASE_SPEED, KP)
        self.heading_deg = wrap_to_180(self.heading_deg + (right - left) * TURN_RATE_DEG_PER_CMD)
        heading_rad = np.radians(self.heading_deg)
        step_vec = SIM_SPEED_MPS * DT * np.array([np.sin(heading_rad), np.cos(heading_rad)])
        self.pos = self.pos + step_vec


def build_world():
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    plane_id = p.loadURDF("plane100.urdf")  # 100x100m tile, big enough to cover the 80x60m field
    grass_texture_id = p.loadTexture(GRASS_TEXTURE_PATH)
    p.changeVisualShape(plane_id, -1, textureUniqueId=grass_texture_id, rgbaColor=[1, 1, 1, 1])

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

    husky = p.loadURDF("husky/husky.urdf", basePosition=[ROVER_START[0], ROVER_START[1], HUSKY_SPAWN_Z])
    return husky, pet_id


def set_pet_pose(pet_id, pos):
    p.resetBasePositionAndOrientation(pet_id, [pos[0], pos[1], PET_GROUND_Z], [0, 0, 0, 1])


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


def draw_planned_path(path):
    marker_vis = p.createVisualShape(p.GEOM_CYLINDER, radius=0.08, length=0.05, rgbaColor=[1.0, 0.8, 0.0, 0.8])
    return [
        p.createMultiBody(baseMass=0, baseVisualShapeIndex=marker_vis, basePosition=[e, n, 0.03])
        for e, n in path
    ]


def drop_trail_marker(pos):
    marker_vis = p.createVisualShape(p.GEOM_SPHERE, radius=0.06, rgbaColor=[0.1, 0.3, 0.9, 0.9])
    return p.createMultiBody(baseMass=0, baseVisualShapeIndex=marker_vis, basePosition=[pos[0], pos[1], 0.1])


def set_husky_pose(husky, pos, heading_deg):
    heading_rad = np.radians(heading_deg)
    forward = np.array([np.sin(heading_rad), np.cos(heading_rad)])
    yaw = np.arctan2(forward[1], forward[0])
    quat = p.getQuaternionFromEuler([0, 0, yaw])
    p.resetBasePositionAndOrientation(husky, [pos[0], pos[1], HUSKY_SPAWN_Z], quat)


def _status_label(state_name):
    return {
        "SEARCHING": "SEARCHING -- arrows move pet, SPACE triggers, R resets, WASD/Z/X/IJKL camera",
        "APPROACHING": "APPROACHING pet -- R resets, WASD/Z/X/IJKL camera",
        "COMFORTING": "FOUND THE PET! -- R to reset, WASD/Z/X/IJKL camera",
    }.get(state_name, state_name)


def run_live(sim, husky, pet_id):
    import time

    import cv2

    cv2.namedWindow(ONBOARD_CAM_WINDOW_NAME, cv2.WINDOW_AUTOSIZE)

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
        _status_label(sim.fsm.state.name), STATUS_TEXT_POS, textColorRGB=[1, 1, 1], textSize=1.5,
    )
    pet_pos = np.array(INITIAL_PET_POS, dtype=float)
    marker_ids = []
    path_drawn = False
    step_i = 0
    fail_message_id = None
    fail_message_expire_step = -1
    onboard_frame = render_onboard_camera(sim.pos, sim.heading_deg, onboard_pan_deg, onboard_tilt_deg)

    print("Live window running.")
    print("  - Arrow keys move the pet (dog model) while SEARCHING.")
    print("  - SPACE triggers the pet sound and starts the search.")
    print("  - R resets everything (rover, pet, mission state) at any time.")
    print("  - WASD orbits/tilts the 3rd-person camera, Z/X zooms in/out (tracks the rover).")
    print(f"  - '{ONBOARD_CAM_WINDOW_NAME}' window shows the rover's onboard camera feed.")
    print("  - IJKL pans/tilts the onboard camera itself, independent of the rover's heading.")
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
                pet_pos = np.array(INITIAL_PET_POS, dtype=float)
                set_pet_pose(pet_id, pet_pos)
                set_husky_pose(husky, sim.pos, sim.heading_deg)
                if fail_message_id is not None:
                    p.removeUserDebugItem(fail_message_id)
                    fail_message_id = None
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
                    pet_pos = pet_pos + move * PET_MOVE_SPEED_MPS * DT
                    pet_pos = np.clip(pet_pos, BOUNDS[0], BOUNDS[1])
                    set_pet_pose(pet_id, pet_pos)

                space_down = bool(events.get(SPACEBAR, 0) & p.KEY_IS_DOWN)
                if space_down and not space_was_down:
                    ok, message = sim.trigger_pet_sound(pet_pos)
                    if not ok and message:
                        if fail_message_id is not None:
                            p.removeUserDebugItem(fail_message_id)
                        fail_message_id = p.addUserDebugText(
                            message, FAIL_MESSAGE_POS, textColorRGB=[1, 0.2, 0.2], textSize=1.5,
                        )
                        fail_message_expire_step = step_i + FAIL_MESSAGE_DURATION_STEPS
                space_was_down = space_down
            else:
                space_was_down = False

            if fail_message_id is not None and step_i >= fail_message_expire_step:
                p.removeUserDebugItem(fail_message_id)
                fail_message_id = None

            if sim.fsm.state.name == "APPROACHING" and not path_drawn:
                marker_ids.extend(draw_planned_path(sim.path))
                path_drawn = True

            sim.step()
            set_husky_pose(husky, sim.pos, sim.heading_deg)
            if sim.fsm.state.name == "APPROACHING" and step_i % TRAIL_MARKER_EVERY_N_STEPS == 0:
                marker_ids.append(drop_trail_marker(sim.pos))

            # Re-applied every frame (not just on camera_changed) since the
            # look-at target tracks the rover's live position as it moves.
            apply_camera()

            p.removeUserDebugItem(status_text_id)
            status_text_id = p.addUserDebugText(
                _status_label(sim.fsm.state.name), STATUS_TEXT_POS, textColorRGB=[1, 1, 1], textSize=1.5,
            )

            # Expensive (~115-180ms on this scene) regardless of renderer --
            # only re-rendered every Nth step so it doesn't stall keyboard
            # responsiveness in between; the window just keeps showing the
            # last frame otherwise. See ONBOARD_RENDER_EVERY_N_STEPS.
            if step_i % ONBOARD_RENDER_EVERY_N_STEPS == 0:
                onboard_frame = render_onboard_camera(sim.pos, sim.heading_deg, onboard_pan_deg, onboard_tilt_deg)
            cv2.imshow(ONBOARD_CAM_WINDOW_NAME, onboard_frame)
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
        if sim.fsm.state.name == "APPROACHING" and i % TRAIL_MARKER_EVERY_N_STEPS == 0:
            drop_trail_marker(sim.pos)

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


def run(save_path=None, live=False, max_steps=1500):
    p.connect(p.GUI if live else p.DIRECT)
    p.setGravity(0, 0, -9.8)

    sim = PetRescueSim()
    husky, pet_id = build_world()

    if live:
        run_live(sim, husky, pet_id)
    else:
        run_headless_to_gif(sim, husky, pet_id, save_path, max_steps)

    if p.isConnected():
        p.disconnect()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", action="store_true", help="open a live GUI window instead of rendering headless")
    parser.add_argument("--save", metavar="PATH", help="save animation to PATH (e.g. a .gif)")
    args = parser.parse_args()
    if not args.live and not args.save:
        parser.error("pass --live for a GUI window or --save PATH to render a GIF")
    run(save_path=args.save, live=args.live)
