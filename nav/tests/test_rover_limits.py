import math

from paws_nav import rover_limits as rl


def test_throttle_is_clamped_like_the_firmware():
    assert rl.clamp_throttle(0.3) == 0.2
    assert rl.clamp_throttle(-0.5) == -0.2
    assert rl.clamp_throttle(0.1) == 0.1
    assert rl.clamp_throttle(0) == 0


def test_missing_or_invalid_sonar_blocks_forward_motion():
    assert rl.forward_blocked_by_sonar(None)
    assert rl.forward_blocked_by_sonar(math.nan)


def test_close_sonar_blocks_and_clear_sonar_allows():
    assert "30 cm" in rl.forward_blocked_by_sonar(30)
    assert rl.forward_blocked_by_sonar(39.9)
    assert rl.forward_blocked_by_sonar(40) is None
    assert rl.forward_blocked_by_sonar(250) is None


def test_scripts_pause_before_the_firmware_refuses():
    assert rl.SONAR_PAUSE_CM > rl.MIN_FORWARD_SONAR_CM
    assert rl.forward_blocked_by_sonar(45, rl.SONAR_PAUSE_CM)
    assert rl.forward_blocked_by_sonar(45) is None


def test_only_a_zeroed_forward_command_counts_as_refused():
    assert rl.firmware_refused(0.2, 0.0)
    assert not rl.firmware_refused(0.2, 0.2)
    assert not rl.firmware_refused(0.0, 0.0)  # a stop command being applied is normal
    assert not rl.firmware_refused(-0.1, -0.1)  # reverse has no sonar interlock
