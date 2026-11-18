"""Open-loop lawnmower-style circuit: parallel straight strips joined by
U-turns that alternate left and right (a snake). No GPS, no heading
feedback, no obstacle sensing -- just timed throttle/steering commands to
the ESP32, like box_test.py. This is NOT the search algorithm, only a
path that looks like one.

The rover steers like a car and can't pivot, so a U-turn is a curve:
  quarter-turn at full lock  ->  optional straight  ->  quarter-turn
The gap between neighbouring strips is about 2 x (turning radius) plus
whatever the optional straight adds (--spacing-s). Neither the radius nor
the speed has been measured, so all timings are guesses to tune by eye:

  1. python scripts/later_tests/lawnmower_circuit.py --strips 2     # one U-turn only
     Does the rover come out of it heading back parallel to where it
     started? Raise/lower --turn-s until it does (that's 90 deg per
     quarter-turn).
  2. Raise --strips once the U-turn looks right, and use --spacing-s to
     widen the gap between strips.

Sign convention (same as the rest of the stack): negative steering =
left, positive = right. Run motor_driver.py's bench check first. There is
no obstacle sensing here, so use a clear area with someone ready to cut
power; Ctrl+C stops it immediately and the ESP32 stops the motors
anyway if commands stop for 1 s.

Usage:
    python scripts/later_tests/lawnmower_circuit.py --dry-run          # print the plan only
    python scripts/later_tests/lawnmower_circuit.py                     # drive it
"""

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # nav/scripts: motor_driver, obstacle_demo, ...
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # nav: paws_nav

from paws_nav import rover_limits

COMMAND_HZ = 5.0  # resend rate; must stay well under the ESP32's 500 ms failsafe


def build_plan(strips, strip_s, turn_s, spacing_s, throttle, steer_deg, first_turn="left"):
    """Return a list of (name, throttle, steering_deg, duration_s)."""
    if strips < 1:
        raise ValueError("strips must be at least 1")
    sign = -1.0 if first_turn == "left" else 1.0
    plan = []
    for i in range(1, strips + 1):
        plan.append((f"strip {i}/{strips}", throttle, 0.0, strip_s))
        if i == strips:
            break
        side = "left" if sign < 0 else "right"
        plan.append((f"U-turn {i} ({side}) quarter 1", throttle, sign * steer_deg, turn_s))
        if spacing_s > 0:
            plan.append((f"U-turn {i} ({side}) gap", throttle, 0.0, spacing_s))
        plan.append((f"U-turn {i} ({side}) quarter 2", throttle, sign * steer_deg, turn_s))
        sign = -sign
    return plan


def drive_for(send, throttle, steering_deg, duration_s):
    """Resend one command at COMMAND_HZ for duration_s of real time.

    `send` may return the (throttle, steering) the rover actually applied (motor_driver does). If forward
    throttle keeps coming back zeroed, the firmware's sonar interlock is refusing it: stop with a clear error
    instead of carrying on with a rover that is not moving.
    """
    period_s = 1.0 / COMMAND_HZ
    end = time.monotonic() + duration_s
    refused = 0
    while True:
        remaining = end - time.monotonic()
        if remaining <= 0:
            return
        applied = send(throttle, steering_deg)
        if applied is not None:
            refused = refused + 1 if rover_limits.firmware_refused(throttle, applied[0]) else 0
            if refused >= rover_limits.REFUSED_LIMIT:
                raise RuntimeError(rover_limits.REFUSED_MESSAGE)
        time.sleep(min(period_s, remaining))


def parse_args():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--strips", type=int, default=4, help="number of straight strips (default 4)")
    p.add_argument("--strip-s", type=float, default=3.0, help="seconds per straight strip")
    p.add_argument("--turn-s", type=float, default=1.5, help="seconds at full lock for each 90 deg quarter-turn (UNTUNED guess)")
    p.add_argument("--spacing-s", type=float, default=0.0, help="extra straight seconds in the middle of each U-turn to widen the gap between strips")
    p.add_argument("--throttle", type=float, default=rover_limits.MAX_THROTTLE, help="the rover caps throttle at 0.2")
    p.add_argument("--steer", type=float, default=30.0, help="steering magnitude in degrees for turns (30 = full lock)")
    p.add_argument("--first-turn", choices=("left", "right"), default="left")
    p.add_argument("--dry-run", action="store_true", help="print the plan and total time; never touch the ESP32")
    return p.parse_args()


def main():
    args = parse_args()
    if args.throttle > rover_limits.MAX_THROTTLE:
        print(f"Throttle {args.throttle} is above the rover's cap; using {rover_limits.MAX_THROTTLE}.")
        args.throttle = rover_limits.MAX_THROTTLE
    plan = build_plan(args.strips, args.strip_s, args.turn_s, args.spacing_s, args.throttle, args.steer, args.first_turn)
    total = sum(step[3] for step in plan)

    print(f"Lawnmower circuit: {args.strips} strips, first U-turn {args.first_turn}, about {total:.1f} s total")
    for name, throttle, steering, duration in plan:
        print(f"  {name:<28} throttle {throttle:.2f}  steering {steering:+5.1f}  for {duration:.1f} s")
    if args.dry_run:
        return

    import motor_driver

    print("\nThis will MOVE the rover. Clear area, hand on the power. Ctrl+C stops it. Starting in:")
    try:
        for n in (3, 2, 1):
            print(f"  {n}...")
            time.sleep(1.0)
        for name, throttle, steering, duration in plan:
            print(f"-- {name} --")
            drive_for(lambda t, s: motor_driver.send_motor_command(t, s, verbose=False), throttle, steering, duration)
        print("Circuit complete.")
    except KeyboardInterrupt:
        print("\nInterrupted.")
    except RuntimeError as e:
        print(f"\nStopping: {e}")
    finally:
        motor_driver.stop()
        print("Stopped.")


if __name__ == "__main__":
    main()
