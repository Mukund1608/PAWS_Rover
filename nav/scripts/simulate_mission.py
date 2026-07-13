"""End-to-end mission demo: SEARCHING -> APPROACHING -> TARGET_REACHED,
driven by the real paws_nav modules -- lawnmower, heading_controller,
mission_fsm, visual_servo -- with a synthetic kinematic rover standing in
for real GPS/motors, and a synthetic camera model standing in for a real
CV pipeline. No hardware, no ROS: this exercises the same core-logic
functions the ROS node will eventually call.

Run live (pops up an animation window):

    .venv/bin/python scripts/simulate_mission.py

Save a GIF instead (for slides / no display available):

    .venv/bin/python scripts/simulate_mission.py --save scripts/mission_demo.gif

Scope: stops at TARGET_REACHED (rover arrives at the target and the FSM
flips to COMFORTING). COMFORTING/DELIVERING/REPORTING/RETURNING have no
movement or sensing logic behind them yet, so they aren't simulated here.
"""

import argparse
import os
import sys

import matplotlib.animation as animation
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from paws_nav.heading_controller import compute_motor_commands, wrap_to_180
from paws_nav.lawnmower import generate_lawnmower_path
from paws_nav.mission_fsm import MissionEvent, MissionFSM, Target
from paws_nav.visual_servo import Detection, compute_target_bearing, is_target_reached

BOUNDARY = np.array([[0.0, 0.0], [40.0, 0.0], [40.0, 30.0], [0.0, 30.0]])
SWATH_WIDTH_M = 6.0
TARGET_POS = np.array([25.0, 18.0])
DETECTION_RANGE_M = 10.0

BASE_SPEED = 1.0
KP = 1.5
SIM_SPEED_MPS = 3.0
TURN_RATE_DEG_PER_CMD = 25.0
DT = 0.15
WAYPOINT_TOLERANCE_M = 1.0

CAMERA_FOV_DEG = 60.0
IMAGE_WIDTH_PX = 640.0
IMAGE_HEIGHT_PX = 480.0
REACHED_AREA_RATIO = 0.3
BBOX_PX_PER_METER = 600.0  # tuned so bbox crosses REACHED_AREA_RATIO around ~1.7m out


def enu_bearing_deg(delta_east, delta_north):
    """Compass bearing (0=N, 90=E) of an ENU displacement. Sim-only glue --
    bearing.py works on lat/lon; the sim stays in local ENU meters (like
    lawnmower does), so this is the ENU-native equivalent of the same
    compass convention.
    """
    return np.degrees(np.arctan2(delta_east, delta_north)) % 360.0


def synthesize_detection(rover_pos, rover_heading_deg, target_pos):
    """Fake camera frame: turn true rover->target geometry into the
    Detection a real CV pipeline would hand to visual_servo. Bounding box
    size grows as distance shrinks, standing in for a real detector's box.
    """
    delta = target_pos - rover_pos
    distance_m = float(np.linalg.norm(delta))
    true_bearing = enu_bearing_deg(delta[0], delta[1])
    bearing_error_deg = wrap_to_180(true_bearing - rover_heading_deg)

    half_width = IMAGE_WIDTH_PX / 2.0
    offset_x_px = (bearing_error_deg / (CAMERA_FOV_DEG / 2.0)) * half_width
    offset_x_px = float(np.clip(offset_x_px, -half_width, half_width))

    bbox_side = float(np.clip(BBOX_PX_PER_METER / max(distance_m, 0.5), 10.0, IMAGE_WIDTH_PX))
    detection = Detection(
        offset_x_px=offset_x_px,
        bbox_width_px=bbox_side,
        bbox_height_px=bbox_side * 0.75,
        image_width_px=IMAGE_WIDTH_PX,
        image_height_px=IMAGE_HEIGHT_PX,
    )
    return detection, distance_m


class MissionSim:
    def __init__(self):
        self.waypoints = generate_lawnmower_path(BOUNDARY, SWATH_WIDTH_M)
        self.wp_idx = 0
        self.pos = self.waypoints[0].copy()
        self.heading_deg = 0.0
        self.fsm = MissionFSM()
        self.fsm.handle_event(MissionEvent.INIT_COMPLETE)
        self.trail = [self.pos.copy()]
        self.distance_to_target = float(np.linalg.norm(TARGET_POS - self.pos))
        self.done = False

    def step(self):
        if self.done:
            return

        if self.fsm.state.name == "SEARCHING":
            self._step_searching()
        elif self.fsm.state.name == "APPROACHING":
            self._step_approaching()
        else:
            self.done = True

    def _step_searching(self):
        self.distance_to_target = float(np.linalg.norm(TARGET_POS - self.pos))
        if self.distance_to_target <= DETECTION_RANGE_M:
            self.fsm.handle_event(MissionEvent.TARGET_DETECTED, target=Target(label="dog", confidence=0.92))
            return

        wp = self.waypoints[self.wp_idx]
        delta = wp - self.pos
        if np.linalg.norm(delta) <= WAYPOINT_TOLERANCE_M and self.wp_idx < len(self.waypoints) - 1:
            self.wp_idx += 1
            wp = self.waypoints[self.wp_idx]
            delta = wp - self.pos

        target_bearing = enu_bearing_deg(delta[0], delta[1])
        self._drive_toward(target_bearing)

    def _step_approaching(self):
        detection, distance_m = synthesize_detection(self.pos, self.heading_deg, TARGET_POS)
        self.distance_to_target = distance_m

        if is_target_reached(detection, REACHED_AREA_RATIO):
            self.fsm.handle_event(MissionEvent.TARGET_REACHED)
            self.done = True
            return

        target_bearing = compute_target_bearing(self.heading_deg, detection, CAMERA_FOV_DEG)
        self._drive_toward(target_bearing)

    def _drive_toward(self, target_bearing_deg):
        left, right = compute_motor_commands(self.heading_deg, target_bearing_deg, BASE_SPEED, KP)
        self.heading_deg = wrap_to_180(self.heading_deg + (right - left) * TURN_RATE_DEG_PER_CMD)
        heading_rad = np.radians(self.heading_deg)
        step_vec = SIM_SPEED_MPS * DT * np.array([np.sin(heading_rad), np.cos(heading_rad)])
        self.pos = self.pos + step_vec
        self.trail.append(self.pos.copy())


def run(save_path=None, max_frames=500):
    sim = MissionSim()

    fig, ax = plt.subplots(figsize=(7, 6))
    margin = 5
    ax.set_xlim(BOUNDARY[:, 0].min() - margin, BOUNDARY[:, 0].max() + margin)
    ax.set_ylim(BOUNDARY[:, 1].min() - margin, BOUNDARY[:, 1].max() + margin)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("east (m)")
    ax.set_ylabel("north (m)")
    ax.set_title("PAWS rover mission simulation")

    ax.plot(sim.waypoints[:, 0], sim.waypoints[:, 1], "--", color="gray", alpha=0.5, label="search path")
    ax.plot(*TARGET_POS, "r*", markersize=18, label="target (dog)")
    detection_circle = plt.Circle(TARGET_POS, DETECTION_RANGE_M, color="r", fill=False, linestyle=":", alpha=0.4)
    ax.add_patch(detection_circle)

    trail_line, = ax.plot([], [], "-", color="tab:blue", linewidth=1.5, label="rover trail")
    rover_dot = ax.scatter([], [], s=90, color="tab:blue", zorder=5, label="rover")
    heading_arrow = ax.quiver([sim.pos[0]], [sim.pos[1]], [0], [1], color="tab:blue", scale=12, width=0.008, zorder=6)
    state_text = ax.text(
        0.02, 0.98, "", transform=ax.transAxes, va="top", fontsize=11,
        bbox=dict(boxstyle="round", facecolor="white", alpha=0.85),
    )
    ax.legend(loc="lower right", fontsize=8)

    def update(_frame):
        if not sim.done:
            sim.step()

        trail = np.array(sim.trail)
        trail_line.set_data(trail[:, 0], trail[:, 1])
        rover_dot.set_offsets([sim.pos])

        heading_rad = np.radians(sim.heading_deg)
        heading_arrow.set_offsets([sim.pos])
        heading_arrow.set_UVC([np.sin(heading_rad)], [np.cos(heading_rad)])

        state_text.set_text(
            f"FSM state: {sim.fsm.state.name}\n"
            f"heading: {sim.heading_deg:6.1f} deg\n"
            f"dist to target: {sim.distance_to_target:5.1f} m"
        )
        return trail_line, rover_dot, heading_arrow, state_text

    anim = animation.FuncAnimation(fig, update, frames=max_frames, interval=30, blit=False, repeat=False)

    if save_path:
        anim.save(save_path, writer="pillow", fps=25)
        print(f"Saved animation to {save_path}")
    else:
        plt.show()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--save", metavar="PATH", help="save animation to PATH (e.g. a .gif) instead of showing a live window")
    args = parser.parse_args()
    run(save_path=args.save)
