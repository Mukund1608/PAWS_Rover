"""Proportional heading controller: heading error -> differential motor commands.

Pure Python/NumPy, no ROS/hardware dependency. Output is normalized per-side
speed in [-1, 1]; the ESP32-facing ROS node maps this to actual PWM duty
cycle / JSON motor command.
"""

import numpy as np


def wrap_to_180(angle_deg):
    """Wrap an angle in degrees to (-180, 180]."""
    return ((np.asarray(angle_deg, dtype=float) + 180.0) % 360.0) - 180.0


def compute_motor_commands(current_heading_deg, target_bearing_deg, base_speed=1.0, kp=1.0):
    """Proportional controller: heading error -> differential motor commands.

    Args:
        current_heading_deg: rover's current compass heading (0=N, 90=E, ...).
        target_bearing_deg: desired bearing to the target, same convention
            (e.g. from bearing.bearing_deg).
        base_speed: nominal forward speed in [-1, 1] before turn correction.
        kp: proportional gain on the normalized heading error
            (error_deg / 180). Needs empirical tuning on hardware.

    Returns:
        (left_cmd, right_cmd), each clamped to [-1.0, 1.0]. Positive
        heading_error_deg (target clockwise of current heading) increases
        right relative to left. Verify this matches actual wheel wiring
        during hardware bring-up -- compass-clockwise vs REP-103
        counter-clockwise yaw conventions can flip the expected turn
        direction; swapping is just a sign flip on kp.
    """
    current = np.asarray(current_heading_deg, dtype=float)
    target = np.asarray(target_bearing_deg, dtype=float)

    error_deg = wrap_to_180(target - current)
    error_norm = error_deg / 180.0
    turn = np.clip(kp * error_norm, -1.0, 1.0)

    left = np.clip(base_speed - turn, -1.0, 1.0)
    right = np.clip(base_speed + turn, -1.0, 1.0)
    return left, right
