"""3D obstacle-course demo: rover finds and follows the best path around a
block and a tree to reach a destination, rendered in PyBullet.

Uses the real paws_nav modules -- path_planning.plan_path (A*) for the
route, heading_controller.compute_motor_commands for steering -- driving a
Husky rover model kinematically (position/heading set directly from the
controller output each step, not physics-driven wheel torques; same
"trust the tested core logic, skip physics-accuracy" approach as the other
simulation scripts in this repo). No ROS, no ESP32, no ground-truth GPS/CV
hardware -- this is a planning+control demo, not a sensor-fidelity one.

Requires the paws_sim3d conda env (pybullet has no macOS wheels on PyPI;
see nav/CHECKPOINT.md for why):

    conda run -n paws_sim3d python scripts/simulate_pybullet_obstacle_course.py

Live GUI window (for the actual meeting demo):

    conda run -n paws_sim3d python scripts/simulate_pybullet_obstacle_course.py --live

Save a GIF instead (headless, for slides / no display):

    conda run -n paws_sim3d python scripts/simulate_pybullet_obstacle_course.py --save scripts/pybullet_obstacle_course.gif
"""

import argparse
import os
import sys

import numpy as np
import pybullet as p
import pybullet_data

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from paws_nav.heading_controller import compute_motor_commands, wrap_to_180
from paws_nav.path_planning import BoxObstacle, CircleObstacle, plan_path

BOUNDS = ((0.0, 0.0), (20.0, 10.0))
CELL_SIZE_M = 0.25
INFLATION_M = 0.4  # ~Husky half-width + margin

START = (1.0, 5.0)
GOAL = (19.0, 5.0)

BLOCK = BoxObstacle(min_corner=(7.0, 3.5), max_corner=(9.0, 6.5))
TREE = CircleObstacle(center=(14.0, 6.0), radius_m=1.8)

BASE_SPEED = 1.0
KP = 1.5
SIM_SPEED_MPS = 1.5
TURN_RATE_DEG_PER_CMD = 30.0
DT = 0.1
WAYPOINT_TOLERANCE_M = 0.3

HUSKY_SPAWN_Z = 0.15
TRAIL_MARKER_EVERY_N_STEPS = 8


def enu_bearing_deg(delta_east, delta_north):
    """Compass bearing (0=N, 90=E) of an ENU displacement -- ENU-native
    equivalent of bearing.py's convention, same as the other sim scripts.
    """
    return np.degrees(np.arctan2(delta_east, delta_north)) % 360.0


class ObstacleCourseSim:
    def __init__(self):
        self.path = plan_path(START, GOAL, BOUNDS, CELL_SIZE_M, [BLOCK, TREE], INFLATION_M)
        self.wp_idx = 1  # index 0 is the start itself
        self.pos = np.array(START, dtype=float)
        self.heading_deg = enu_bearing_deg(*(self.path[1] - self.path[0]))
        self.done = False
        self.step_count = 0

    def step(self):
        if self.done:
            return

        target_wp = self.path[self.wp_idx]
        delta = target_wp - self.pos
        if np.linalg.norm(delta) <= WAYPOINT_TOLERANCE_M:
            if self.wp_idx == len(self.path) - 1:
                self.done = True
                return
            self.wp_idx += 1
            target_wp = self.path[self.wp_idx]
            delta = target_wp - self.pos

        target_bearing = enu_bearing_deg(delta[0], delta[1])
        left, right = compute_motor_commands(self.heading_deg, target_bearing, BASE_SPEED, KP)
        self.heading_deg = wrap_to_180(self.heading_deg + (right - left) * TURN_RATE_DEG_PER_CMD)
        heading_rad = np.radians(self.heading_deg)
        step_vec = SIM_SPEED_MPS * DT * np.array([np.sin(heading_rad), np.cos(heading_rad)])
        self.pos = self.pos + step_vec
        self.step_count += 1


def build_world():
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.loadURDF("plane.urdf")

    block_center = (
        (BLOCK.min_corner[0] + BLOCK.max_corner[0]) / 2.0,
        (BLOCK.min_corner[1] + BLOCK.max_corner[1]) / 2.0,
    )
    block_half_extents = [
        (BLOCK.max_corner[0] - BLOCK.min_corner[0]) / 2.0,
        (BLOCK.max_corner[1] - BLOCK.min_corner[1]) / 2.0,
        0.5,
    ]
    block_col = p.createCollisionShape(p.GEOM_BOX, halfExtents=block_half_extents)
    block_vis = p.createVisualShape(p.GEOM_BOX, halfExtents=block_half_extents, rgbaColor=[0.55, 0.4, 0.25, 1.0])
    p.createMultiBody(
        baseMass=0,
        baseCollisionShapeIndex=block_col,
        baseVisualShapeIndex=block_vis,
        basePosition=[block_center[0], block_center[1], block_half_extents[2]],
    )

    trunk_col = p.createCollisionShape(p.GEOM_CYLINDER, radius=0.3, height=2.0)
    trunk_vis = p.createVisualShape(p.GEOM_CYLINDER, radius=0.3, length=2.0, rgbaColor=[0.4, 0.26, 0.13, 1.0])
    p.createMultiBody(
        baseMass=0,
        baseCollisionShapeIndex=trunk_col,
        baseVisualShapeIndex=trunk_vis,
        basePosition=[TREE.center[0], TREE.center[1], 1.0],
    )
    canopy_vis = p.createVisualShape(p.GEOM_SPHERE, radius=TREE.radius_m, rgbaColor=[0.1, 0.55, 0.15, 0.9])
    p.createMultiBody(
        baseMass=0,
        baseVisualShapeIndex=canopy_vis,
        basePosition=[TREE.center[0], TREE.center[1], 2.0 + TREE.radius_m * 0.5],
    )

    goal_vis = p.createVisualShape(p.GEOM_SPHERE, radius=0.3, rgbaColor=[0.1, 0.8, 0.1, 1.0])
    p.createMultiBody(baseMass=0, baseVisualShapeIndex=goal_vis, basePosition=[GOAL[0], GOAL[1], 0.3])

    husky = p.loadURDF("husky/husky.urdf", basePosition=[START[0], START[1], HUSKY_SPAWN_Z])
    return husky


def draw_planned_path(path):
    marker_vis = p.createVisualShape(p.GEOM_CYLINDER, radius=0.08, length=0.05, rgbaColor=[1.0, 0.8, 0.0, 0.8])
    for e, n in path:
        p.createMultiBody(baseMass=0, baseVisualShapeIndex=marker_vis, basePosition=[e, n, 0.03])


def drop_trail_marker(pos):
    marker_vis = p.createVisualShape(p.GEOM_SPHERE, radius=0.06, rgbaColor=[0.1, 0.3, 0.9, 0.9])
    p.createMultiBody(baseMass=0, baseVisualShapeIndex=marker_vis, basePosition=[pos[0], pos[1], 0.1])


def set_husky_pose(husky, pos, heading_deg):
    heading_rad = np.radians(heading_deg)
    forward = np.array([np.sin(heading_rad), np.cos(heading_rad)])
    yaw = np.arctan2(forward[1], forward[0])
    quat = p.getQuaternionFromEuler([0, 0, yaw])
    p.resetBasePositionAndOrientation(husky, [pos[0], pos[1], HUSKY_SPAWN_Z], quat)


def run(save_path=None, live=False, max_steps=2000):
    p.connect(p.GUI if live else p.DIRECT)
    p.setGravity(0, 0, -9.8)

    sim = ObstacleCourseSim()
    husky = build_world()
    draw_planned_path(sim.path)

    view_matrix = p.computeViewMatrixFromYawPitchRoll(
        cameraTargetPosition=[10.0, 5.0, 0.0], distance=17.0, yaw=-60, pitch=-45, roll=0, upAxisIndex=2,
    )
    width, height = 960, 540
    proj_matrix = p.computeProjectionMatrixFOV(fov=55, aspect=width / height, nearVal=0.1, farVal=100.0)

    frames = []
    for i in range(max_steps):
        sim.step()
        set_husky_pose(husky, sim.pos, sim.heading_deg)
        if i % TRAIL_MARKER_EVERY_N_STEPS == 0:
            drop_trail_marker(sim.pos)

        if live:
            p.stepSimulation()
        elif save_path:
            _, _, rgb, _, _ = p.getCameraImage(
                width, height, viewMatrix=view_matrix, projectionMatrix=proj_matrix,
                renderer=p.ER_TINY_RENDERER,
            )
            frames.append(np.reshape(rgb, (height, width, 4))[:, :, :3])

        if sim.done:
            for _ in range(10):
                if save_path and not live:
                    _, _, rgb, _, _ = p.getCameraImage(
                        width, height, viewMatrix=view_matrix, projectionMatrix=proj_matrix,
                        renderer=p.ER_TINY_RENDERER,
                    )
                    frames.append(np.reshape(rgb, (height, width, 4))[:, :, :3])
            break

    print(f"Reached goal: {sim.done}, steps: {sim.step_count}, final pos: {sim.pos}")

    if save_path:
        from PIL import Image
        images = [Image.fromarray(f, mode="RGB") for f in frames]
        images[0].save(save_path, save_all=True, append_images=images[1:], duration=40, loop=0)
        print(f"Saved animation to {save_path}")
    elif live:
        print("Live window running. Close it or Ctrl+C to exit.")
        try:
            while p.isConnected():
                p.stepSimulation()
        except KeyboardInterrupt:
            pass

    p.disconnect()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", action="store_true", help="open a live GUI window instead of rendering headless")
    parser.add_argument("--save", metavar="PATH", help="save animation to PATH (e.g. a .gif)")
    args = parser.parse_args()
    if not args.live and not args.save:
        parser.error("pass --live for a GUI window or --save PATH to render a GIF")
    run(save_path=args.save, live=args.live)
