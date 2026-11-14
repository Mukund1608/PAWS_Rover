"""Motor output for the real rover: throttle + steering, via the ESP32 hub.

The rover has one drive motor (a Hobbywing QuicRun 1060 ESC) and one
steering servo -- not independent left/right wheels -- so the output
shape here matches `paws_nav.heading_controller.compute_ackermann_command`
(throttle, steering_deg), not `compute_motor_commands` (left, right).

The ESC and servo are both wired to and driven by the ESP32, not the
Pi directly -- this just sends a command line over esp32_link.py's
shared serial connection; the .ino firmware converts it into actual PWM
pulses. See esp32_firmware/PROTOCOL.md for the exact line format, and
esp32_firmware/paws_rover_firmware.ino's writeMotorOutputs() for two
unverified assumptions (ESC neutral point, steering sign) that need to
be checked on the bench before trusting this on the rover.
"""

import time
import math

import esp32_link

MAX_STEERING_DEG = 30.0  # must match compute_ackermann_command's max_steering_deg


def send_motor_command(throttle, steering_deg, verbose=True):
    """Send one throttle/steering command cycle to the real rover.

    Args:
        throttle: normalized speed in [-1.0, 1.0], straight from
            heading_controller.compute_ackermann_command().
        steering_deg: steering angle in [-MAX_STEERING_DEG, MAX_STEERING_DEG].
        verbose: print each command. Callers that already log their own
            per-frame status (e.g. obstacle_demo.py) pass False.

    Must be called continuously (e.g. from heading_bridge.py's loop),
    not just once -- the ESP32 firmware stops the motors if it doesn't
    receive a command for 500 ms (see PROTOCOL.md's failsafe).
    """
    throttle,steering_deg=float(throttle),float(steering_deg)
    if not math.isfinite(throttle) or not math.isfinite(steering_deg):
        esp32_link.get_link().send_command(0,0)
        raise ValueError('Motor command must be finite')
    actual=esp32_link.get_link().send_command(throttle,steering_deg)
    if verbose:print(f"[motor_driver] actual throttle={actual[0]:+.2f}, steering={actual[1]:+.1f}")
    return actual



def stop():
    """Convenience helper -- zero throttle, centered steering. Real
    callers should call this on shutdown/Ctrl+C so the rover doesn't
    keep driving on its last command if the main loop dies (though the
    firmware's own failsafe will also catch this within ~500 ms).
    """
    send_motor_command(0.0, 0.0)


if __name__ == "__main__":
    print("Motor driver bench test -- sends a short throttle/steering sequence (Ctrl+C to stop).")
    print("VERIFY on the bench, wheels off the ground, before trusting this on the rover:")
    print("  - throttle=0 should mean the motor does NOT spin (see PROTOCOL.md's ESC neutral point note)")
    print("  - positive steering_deg should steer right (per compute_ackermann_command's convention)")
    try:
        for throttle, steering_deg in [(0.3, 0.0), (0.3, 15.0), (0.3, -15.0), (0.0, 0.0)]:
            send_motor_command(throttle, steering_deg)
            time.sleep(1.5)
    except KeyboardInterrupt:
        pass
    finally:
        stop()
