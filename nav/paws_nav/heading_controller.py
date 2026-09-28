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


def compute_ackermann_command(current_heading_deg, target_bearing_deg, base_throttle=1.0, kp=1.0, max_steering_deg=30.0):
    """Proportional controller: heading error -> (throttle, steering_deg).

    For a car-style rover with one drive motor (throttle) and one
    steering axis (a single servo angle), instead of independent
    left/right wheel speeds -- see `compute_motor_commands` for that
    variant. Same proportional-control idea, different actuator model.

    Args:
        current_heading_deg: rover's current heading (0=N, 90=E, ...).
        target_bearing_deg: desired bearing to the target, same convention.
        base_throttle: nominal forward throttle in [-1, 1]. Not reduced
            for sharp turns here -- if the real ESC/servo combo needs to
            slow down for a sharp turn, that's a hardware-specific
            tuning decision to add once tested on the rover.
        kp: proportional gain on the normalized heading error
            (error_deg / 180). Needs empirical tuning on hardware.
        max_steering_deg: the servo's usable steering range from center,
            e.g. 30 means the output is clamped to [-30, 30] degrees.
            Required -- it's a physical property of the steering linkage,
            same reasoning as `is_target_reached`'s `reached_area_ratio`.

    Returns:
        (throttle, steering_deg). `throttle` is clamped to [-1.0, 1.0].
        `steering_deg` is clamped to [-max_steering_deg, max_steering_deg],
        positive meaning steer toward target-clockwise-of-current (right).
        Verify sign convention against the real servo linkage at
        hardware bring-up -- swapping is just a sign flip on kp.
    """
    current = np.asarray(current_heading_deg, dtype=float)
    target = np.asarray(target_bearing_deg, dtype=float)

    error_deg = wrap_to_180(target - current)
    error_norm = error_deg / 180.0
    steering_deg = np.clip(kp * error_norm * max_steering_deg, -max_steering_deg, max_steering_deg)
    throttle = np.clip(base_throttle, -1.0, 1.0)
    return float(throttle), float(steering_deg)
