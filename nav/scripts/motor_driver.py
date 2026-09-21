"""Motor output for the real rover -- PLACEHOLDER.

`paws_nav.heading_controller.compute_motor_commands()` already outputs
exactly what a real motor driver needs: normalized per-side speeds
`(left_cmd, right_cmd)`, each in [-1.0, 1.0]. Nothing about that
function needs to change for real hardware -- this module is just the
missing "last mile" that takes those two numbers and actually does
something with them.

Right now it only logs. Replace `send_motor_command`'s body once the
motor driver hardware/protocol is decided.

Likely real options, per the PDR:
    - Serial to an ESP32 running its own motor-control firmware (this is
      the "ESP32-facing ROS node" heading_controller.py's own docstring
      already anticipates) -- send a small JSON/CSV command each cycle,
      e.g. `{"left": 0.42, "right": -0.10}\\n` over UART.
    - Direct PWM from the Pi's own GPIO pins to a motor driver board
      (e.g. an H-bridge) -- would use something like `gpiozero` or
      `RPi.GPIO` instead of serial.

Whichever it ends up being, only this file needs to change -- every
caller just imports `send_motor_command` and passes it two floats.
"""

import time


def send_motor_command(left_cmd, right_cmd):
    """Send one motor command cycle to the real rover.

    Args:
        left_cmd, right_cmd: normalized per-side speed in [-1.0, 1.0],
            straight from heading_controller.compute_motor_commands().

    PLACEHOLDER: just logs. Swap this body for a real serial/PWM write
    once the motor driver hardware is wired up and its exact protocol
    (baud rate, message format, pin numbers) is known.

    TODO once wired to an ESP32 over serial, for example:
        import serial, json
        _ser = serial.Serial("/dev/ttyUSB0", baudrate=115200, timeout=0.1)
        _ser.write((json.dumps({"left": left_cmd, "right": right_cmd}) + "\\n").encode())

    TODO if driving GPIO/PWM directly instead:
        from gpiozero import Motor
        _left_motor = Motor(forward=17, backward=27)
        _right_motor = Motor(forward=22, backward=23)
        _left_motor.value = left_cmd
        _right_motor.value = right_cmd
    """
    left_cmd = max(-1.0, min(1.0, float(left_cmd)))
    right_cmd = max(-1.0, min(1.0, float(right_cmd)))
    print(f"[motor_driver PLACEHOLDER] left={left_cmd:+.2f}  right={right_cmd:+.2f}")


def stop():
    """Convenience helper -- zero both motors. Real implementations
    should call this on shutdown/Ctrl+C so the rover doesn't drive off
    with its last command if the main loop dies.
    """
    send_motor_command(0.0, 0.0)


if __name__ == "__main__":
    print("Motor driver placeholder self-test (Ctrl+C to stop)...")
    try:
        for cmd in [(0.5, 0.5), (0.5, -0.5), (-0.3, 0.3), (0.0, 0.0)]:
            send_motor_command(*cmd)
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        stop()
