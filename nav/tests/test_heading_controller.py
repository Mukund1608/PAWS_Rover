import numpy as np
import pytest

from paws_nav.heading_controller import compute_ackermann_command, wrap_to_180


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


def test_wraparound_treats_350_to_10_as_small_positive_error():
    # current=350, target=10 is a 20 degree turn toward increasing heading,
    # not a 340 degree turn the other way.
    _, steering = compute_ackermann_command(350.0, 10.0)
    _, expected = compute_ackermann_command(0.0, 20.0)
    assert steering == pytest.approx(expected)
    assert steering > 0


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
