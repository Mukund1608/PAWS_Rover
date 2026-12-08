"""The limits the rover's firmware and Pi link enforce, in one place.

These mirror esp32_firmware/paws_rover_firmware.ino and scripts/esp32_link.py,
which are the source of truth. If those change, change the numbers here.

  - Throttle is clamped to +/-0.20 on both the Pi and the ESP32. Asking for
    more silently gets 0.20.
  - A forward (positive) throttle is only accepted while a fresh sonar echo
    says the way ahead is at least 40 cm clear. Otherwise the command is
    zeroed (throttle AND steering) with no error.
"""

import math

MAX_THROTTLE = 0.20
MAX_STEERING_DEG = 30.0
MIN_FORWARD_SONAR_CM = 40.0  # the firmware refuses forward motion below this
SONAR_PAUSE_CM = 50.0  # our scripts pause a little earlier, so a pause is ours rather than the firmware's refusal
REFUSED_LIMIT = 5  # consecutive refused commands (about 1 s at 5 Hz) before a script gives up

REFUSED_MESSAGE = (
    "The ESP32 is not applying forward throttle (it zeroed the command). It only drives forward while the front "
    "sonar reports a fresh echo at least 40 cm away. Run `python scripts/esp32_link.py` and check sonar_cm."
)


def clamp_throttle(throttle):
    """What the rover will actually apply for a requested throttle."""
    return max(-MAX_THROTTLE, min(MAX_THROTTLE, float(throttle)))


def forward_blocked_by_sonar(sonar_cm, threshold_cm=MIN_FORWARD_SONAR_CM):
    """Why forward motion would be refused for this sonar reading, or None if it is allowed.

    sonar_cm is esp32_link's latest_sonar(): None when there is no fresh valid echo.
    """
    if sonar_cm is None or not math.isfinite(sonar_cm):
        return "no fresh sonar echo"
    if sonar_cm < threshold_cm:
        return f"sonar sees something {sonar_cm:.0f} cm ahead"
    return None


def firmware_refused(requested_throttle, applied_throttle):
    """True if a forward command came back zeroed (the sonar interlock)."""
    return requested_throttle > 0 and applied_throttle <= 0
