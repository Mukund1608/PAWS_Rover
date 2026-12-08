import numpy as np

from paws_nav.local_planner import Chassis, LocalPlanner


def test_margin_intersects_square_even_when_its_center_is_outside():
    planner = LocalPlanner(Chassis(.4699, .127, .3429, .778, .851), .1625, .15, 1.5)
    planner.origin = np.zeros(2, dtype=int)
    clear = np.ones_like(planner.block_at, dtype=bool)
    center = planner.size // 2
    clear[center, center + 7] = False  # nearest edge at 32.5 cm
    origin = np.array([0.])
    assert planner.swept_clear(origin, origin, origin, clear)
    shifted = np.array([.02])  # physical margin now extends to 33.25 cm
    assert not planner.swept_clear(shifted, origin, origin, clear)
    assert planner.swept_clear(shifted, origin, origin, clear, body_only=True)


def test_sweep_catches_blocked_cell_between_clear_endpoints():
    planner = LocalPlanner(Chassis(.4699, .127, .3429, .778, .851), .1625, .15, 1.5)
    planner.origin = np.zeros(2, dtype=int)
    clear = np.ones_like(planner.block_at, dtype=bool)
    center = planner.size // 2
    clear[center + 12, center] = False
    assert not planner.swept_clear(np.zeros(2), np.array([0., 1.]), np.zeros(2), clear)


def test_expired_mask_holds_both_steering_and_throttle_until_next_clear_observation():
    from paws_nav.detour import DetourCourse, DetourSettings, SWERVE

    course = DetourCourse(DetourSettings(chassis=Chassis(.4699, .127, .3429, .778, .851)))
    course.phase = SWERVE
    course.side, course.lane_target = -1, -.45
    course.planner.origin = np.zeros(2, dtype=int)
    course.planner.floor_at.fill(0.)
    course.mask_stamp = 0.
    reason, steering, _ = course.checked_steering(-15., .71, 'swerve')
    assert reason is None and steering == 0. and course.recovery_command(.12) == 0.
    course.mask_stamp = .72
    reason, steering, _ = course.checked_steering(-15., .73, 'swerve')
    assert reason is None and steering == -15. and course.recovery_command(.12) == .12
