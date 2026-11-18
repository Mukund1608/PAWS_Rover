"""Open-loop box-drive test -- no GPS, no heading feedback. Sends timed
throttle/steering commands straight to the ESP32 over motor_driver.py.

For a first indoor test of the motor/steering/ESP32 pipeline itself,
decoupled from GPS entirely (which needs open sky and isn't being
tested here -- see heading_bridge.py for the real GPS-driven version).

IMPORTANT -- this rover steers like a car (one throttle + one steering
servo), not a tank. It cannot pivot in place. "Turning left" here means
driving forward with the wheels turned left, tracing a curve -- not a
stationary rotation. The resulting path is a rounded rectangle, not
four sharp 90-degree corners.

Run motor_driver.py's bench self-test FIRST, wheels off the ground --
this script assumes throttle=0 is neutral and positive steering_deg
turns right, both still unverified as of this writing (see
esp32_firmware/PROTOCOL.md's "Known unverified assumptions").

TURN_DURATION_S below is a guess, not a measurement -- how long a turn
at TURN_STEERING_DEG takes to come around ~90 degrees depends on speed
and the rover's real wheelbase/turning radius, neither of which are
characterized yet. Expect to tune it by eye after watching the first
run, not to get a perfect square on the first try.

Usage:
    python scripts/later_tests/box_test.py
"""

import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # nav/scripts: motor_driver, obstacle_demo, ...
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # nav: paws_nav

import motor_driver
from paws_nav import rover_limits

STRAIGHT_THROTTLE = rover_limits.MAX_THROTTLE  # the firmware caps throttle at 0.2; the 2 s / 1.5 s timings below were tuned at 0.3, so re-tune
STRAIGHT_DURATION_S = 2.0
TURN_THROTTLE = rover_limits.MAX_THROTTLE
TURN_STEERING_DEG = 30.0  # full lock -- tightest curve this steering range allows; negative = left
TURN_DURATION_S = 1.5  # UNTUNED GUESS -- adjust after watching the first run
COMMAND_HZ = 5.0  # resend the same command at this rate -- must stay well under
                   # the ESP32 firmware's 1-second command-timeout failsafe


def drive_for(throttle, steering_deg, duration_s):
    period_s = 1.0 / COMMAND_HZ
    elapsed_s = 0.0
    refused = 0
    while elapsed_s < duration_s:
        applied_throttle, _ = motor_driver.send_motor_command(throttle, steering_deg)
        refused = refused + 1 if rover_limits.firmware_refused(throttle, applied_throttle) else 0
        if refused >= rover_limits.REFUSED_LIMIT:
            raise RuntimeError(rover_limits.REFUSED_MESSAGE)
        time.sleep(period_s)
        elapsed_s += period_s


def run():
    print("Box test: (straight -> left curve) x4. Ctrl+C at any time to stop immediately.")
    try:
        for leg in range(1, 5):
            print(f"-- Leg {leg}/4: straight --")
            drive_for(STRAIGHT_THROTTLE, 0.0, STRAIGHT_DURATION_S)
            print(f"-- Leg {leg}/4: left curve --")
            drive_for(TURN_THROTTLE, -TURN_STEERING_DEG, TURN_DURATION_S)
    except KeyboardInterrupt:
        print("\nInterrupted.")
    except RuntimeError as e:
        print(f"\nStopping: {e}")
    finally:
        motor_driver.stop()
        print("Stopped.")


if __name__ == "__main__":
    run()
