"""Camera-based obstacle avoidance for a car-style (Ackermann) rover.

Pure Python, no ROS/hardware/ML dependency -- takes obstacles already
detected in a camera frame and returns a (throttle, steering) command, so
it can be unit-tested without a camera or a rover.

The rover has one drive motor and one steering servo and cannot pivot in
place, which drives two design choices:
  - Avoidance is "pick a heading that clears everything and steer toward
    it", not "turn in place until clear".
  - An obstacle that is already very close and in the straight-ahead path
    means STOP, not "swerve": at that range the rover cannot turn tightly
    enough to get around it.

Distance is estimated with a cheap proxy, not metres: the bottom edge of a
ground-standing object's bounding box sits lower in the image the closer
the object is (see `bbox_to_obstacle`). That needs no camera height/tilt
calibration, but the thresholds in `AvoidanceParams` depend on how the
camera is mounted and have to be tuned on the real rover.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass


@dataclass(frozen=True)
class Obstacle:
    """One detected obstacle, in the camera's frame of reference.

    left_deg/right_deg: horizontal angular extent relative to the camera
        axis. Negative = left of centre, positive = right (the same sign
        convention as `compute_ackermann_command`'s steering).
    closeness: 0.0 (at the horizon, far) to 1.0 (bottom edge of the image,
        right at the rover's front). A distance proxy, not metres.
    """

    left_deg: float
    right_deg: float
    closeness: float
    label: str = ""
    confidence: float | None = None
    box: tuple | None = None
    fully_visible: bool = False


def bbox_to_obstacle(x1, y1, x2, y2, image_w, image_h, hfov_deg, label="", confidence=None):
    """Convert a pixel bounding box into an `Obstacle`.

    Args:
        x1, y1, x2, y2: box corners in pixels (x1 < x2, y1 < y2).
        image_w, image_h: frame size in pixels.
        hfov_deg: the camera's horizontal field of view. Required -- it's a
            property of the lens (66 for a standard Pi Camera Module 3).
    """
    focal_px = (image_w / 2.0) / math.tan(math.radians(hfov_deg / 2.0))
    centre_x = image_w / 2.0
    left_deg = math.degrees(math.atan2(x1 - centre_x, focal_px))
    right_deg = math.degrees(math.atan2(x2 - centre_x, focal_px))
    closeness = min(max(y2 / image_h, 0.0), 1.0)
    fully_visible = 5 < x1 < x2 < image_w - 5 and 5 < y1 < y2 < image_h - 5
    return Obstacle(left_deg, right_deg, closeness, label, confidence, (x1, y1, x2, y2), fully_visible)


@dataclass
class AvoidanceParams:
    hfov_deg: float = 66.0
    near_start: float = 0.62  # closeness at which an obstacle starts to matter
    near_stop: float = 0.85  # closeness at which one in the straight path forces a stop
    corridor_half_width_deg: float = 8.0  # angular half-width of the rover's own path
    safety_margin_deg: float = 3.0  # extra clearance added to each side of every obstacle
    exit_margin_deg: float = 5.0  # extra clearance required before going straight again after avoiding
    max_steering_deg: float = 30.0  # must match the servo range used everywhere else
    kp: float = 1.5  # steering gain on (gap angle / half-FOV); higher = more decisive swerves
    cruise_throttle: float = 0.25
    slow_factor: float = 0.6  # throttle multiplier while swerving
    hold_s: float = 0.8  # keep the swerve this long after the obstacle leaves the view
    candidate_step_deg: float = 2.0  # resolution of the heading search


@dataclass(frozen=True)
class AvoidanceCommand:
    throttle: float
    steering_deg: float
    state: str  # "CLEAR", "AVOIDING" or "STOP"
    reason: str


class ObstacleAvoider:
    """Stateful wrapper: remembers which way it was swerving so it doesn't
    flip-flop, and keeps swerving briefly after the obstacle drops out of
    the camera's field of view (the camera turns with the rover, so a
    chair being passed leaves the frame before the rover has cleared it).
    """

    def __init__(self, params=None, clock=time.monotonic):
        self.params = params or AvoidanceParams()
        self._clock = clock
        self._prev_sign = 0
        self._hold_until = 0.0
        self._hold_steering = 0.0

    def update(self, obstacles):
        """Return an `AvoidanceCommand` for this frame's obstacles."""
        p = self.params
        now = self._clock()
        relevant = [o for o in obstacles if o.closeness >= p.near_start]

        if not relevant:
            if now < self._hold_until:
                return AvoidanceCommand(
                    p.cruise_throttle * p.slow_factor, self._hold_steering, "AVOIDING", "clearing the obstacle just passed"
                )
            self._prev_sign = 0
            return AvoidanceCommand(p.cruise_throttle, 0.0, "CLEAR", "path clear")

        intervals = [(o.left_deg - p.safety_margin_deg, o.right_deg + p.safety_margin_deg) for o in relevant]

        def overlaps(heading_deg, lo_b, hi_b, extra_deg=0.0):
            half = p.corridor_half_width_deg + extra_deg
            return not (heading_deg + half <= lo_b or heading_deg - half >= hi_b)

        for o, (lo_b, hi_b) in zip(relevant, intervals):
            if o.closeness >= p.near_stop and overlaps(0.0, lo_b, hi_b):
                self._hold_until = 0.0
                return AvoidanceCommand(0.0, 0.0, "STOP", f"{o.label or 'obstacle'} too close ahead")

        committed = self._prev_sign != 0
        extra = p.exit_margin_deg if committed else 0.0
        if not any(overlaps(0.0, lo_b, hi_b, extra) for lo_b, hi_b in intervals):
            if committed:
                self._prev_sign = 0
            return AvoidanceCommand(p.cruise_throttle, 0.0, "CLEAR", "obstacle nearby but path is free")

        preferred = self._prev_sign or self._side_away_from(relevant)
        max_candidates = int(p.hfov_deg / 2.0 / p.candidate_step_deg)
        for k in range(1, max_candidates + 1):
            for sign in (preferred, -preferred):
                heading = sign * k * p.candidate_step_deg
                if not any(overlaps(heading, lo_b, hi_b) for lo_b, hi_b in intervals):
                    return self._steer(heading, now)

        self._hold_until = 0.0
        return AvoidanceCommand(0.0, 0.0, "STOP", "no clear gap in view")

    def _side_away_from(self, relevant):
        centre = sum((o.left_deg + o.right_deg) / 2.0 for o in relevant) / len(relevant)
        return 1 if centre <= 0.0 else -1

    def _steer(self, heading_deg, now):
        p = self.params
        steering = p.kp * heading_deg / (p.hfov_deg / 2.0) * p.max_steering_deg
        steering = max(-p.max_steering_deg, min(p.max_steering_deg, steering))
        self._prev_sign = 1 if steering > 0 else -1
        self._hold_until = now + p.hold_s
        self._hold_steering = steering
        direction = "right" if steering > 0 else "left"
        return AvoidanceCommand(p.cruise_throttle * p.slow_factor, steering, "AVOIDING", f"steering {direction} around obstacle")
