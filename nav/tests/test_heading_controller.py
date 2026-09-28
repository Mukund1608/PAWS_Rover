import numpy as np
import pytest

from paws_nav.heading_controller import compute_ackermann_command, compute_motor_commands, wrap_to_180


def test_wrap_to_180_basic_values():
    assert wrap_to_180(0.0) == pytest.approx(0.0)
    assert wrap_to_180(190.0) == pytest.approx(-170.0)
    assert wrap_to_180(-190.0) == pytest.approx(170.0)
    assert wrap_to_180(360.0) == pytest.approx(0.0)
    assert wrap_to_180(-360.0) == pytest.approx(0.0)
    assert wrap_to_180(359.0) == pytest.approx(-1.0)


def test_wrap_to_180_array_input():
    result = wrap_to_180(np.array([0.0, 190.0, -190.0, 359.0]))
    np.testing.assert_allclose(result, [0.0, -170.0, 170.0, -1.0])


def test_zero_error_holds_base_speed_on_both_sides():
    left, right = compute_motor_commands(current_heading_deg=90.0, target_bearing_deg=90.0, base_speed=0.7)
    assert left == pytest.approx(0.7)
    assert right == pytest.approx(0.7)


def test_positive_error_increases_right_relative_to_left():
    # Target is clockwise (to the "right") of current heading.
    left, right = compute_motor_commands(current_heading_deg=0.0, target_bearing_deg=45.0, base_speed=0.5, kp=1.0)
    assert right > left


def test_negative_error_increases_left_relative_to_right():
    left, right = compute_motor_commands(current_heading_deg=45.0, target_bearing_deg=0.0, base_speed=0.5, kp=1.0)
    assert left > right


def test_symmetric_errors_produce_mirrored_commands():
    left_a, right_a = compute_motor_commands(current_heading_deg=0.0, target_bearing_deg=30.0, base_speed=0.6, kp=1.0)
    left_b, right_b = compute_motor_commands(current_heading_deg=0.0, target_bearing_deg=-30.0, base_speed=0.6, kp=1.0)
    assert left_a == pytest.approx(right_b)
    assert right_a == pytest.approx(left_b)


def test_outputs_are_always_clamped_to_unit_range():
    left, right = compute_motor_commands(current_heading_deg=0.0, target_bearing_deg=180.0, base_speed=1.0, kp=10.0)
    assert -1.0 <= left <= 1.0
    assert -1.0 <= right <= 1.0


def test_wraparound_treats_350_to_10_as_small_positive_error():
    # current=350, target=10 is a 20 degree turn toward increasing heading,
    # not a 340 degree turn the other way.
    left, right = compute_motor_commands(current_heading_deg=350.0, target_bearing_deg=10.0, base_speed=0.5, kp=1.0)
    left_small, right_small = compute_motor_commands(
        current_heading_deg=0.0, target_bearing_deg=20.0, base_speed=0.5, kp=1.0
    )
    assert left == pytest.approx(left_small)
    assert right == pytest.approx(right_small)


def test_supports_array_broadcasting():
    current = np.array([0.0, 0.0, 90.0])
    target = np.array([0.0, 45.0, 90.0])
    left, right = compute_motor_commands(current, target, base_speed=0.5, kp=1.0)
    np.testing.assert_allclose(left, [0.5, 0.25, 0.5])
    np.testing.assert_allclose(right, [0.5, 0.75, 0.5])


def test_ackermann_zero_error_holds_throttle_with_no_steering():
    throttle, steering_deg = compute_ackermann_command(
        current_heading_deg=90.0, target_bearing_deg=90.0, base_throttle=0.7, max_steering_deg=30.0
    )
    assert throttle == pytest.approx(0.7)
    assert steering_deg == pytest.approx(0.0)


def test_ackermann_positive_error_steers_right():
    throttle, steering_deg = compute_ackermann_command(
        current_heading_deg=0.0, target_bearing_deg=45.0, base_throttle=0.5, kp=1.0, max_steering_deg=30.0
    )
    assert steering_deg > 0.0


def test_ackermann_negative_error_steers_left():
    throttle, steering_deg = compute_ackermann_command(
        current_heading_deg=45.0, target_bearing_deg=0.0, base_throttle=0.5, kp=1.0, max_steering_deg=30.0
    )
    assert steering_deg < 0.0


def test_ackermann_steering_clamped_to_max_range():
    throttle, steering_deg = compute_ackermann_command(
        current_heading_deg=0.0, target_bearing_deg=180.0, base_throttle=1.0, kp=10.0, max_steering_deg=30.0
    )
    assert -30.0 <= steering_deg <= 30.0
    assert -1.0 <= throttle <= 1.0


def test_ackermann_throttle_independent_of_heading_error():
    throttle_a, _ = compute_ackermann_command(current_heading_deg=0.0, target_bearing_deg=0.0, base_throttle=0.6)
    throttle_b, _ = compute_ackermann_command(current_heading_deg=0.0, target_bearing_deg=90.0, base_throttle=0.6)
    assert throttle_a == pytest.approx(throttle_b)
