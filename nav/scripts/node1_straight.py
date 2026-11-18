"""Node 1 - straight line. When triggered, the rover drives straight for --seconds, then stops.

Open loop: there is no heading sensor, so it drifts. Measure the drift afterwards
and correct it with --trim (steering degrees, + = right).

Before moving: ESP32 telemetry and front sonar (at least 50 cm clear) are checked.
During the run the sonar is a backstop: closer than 50 cm ends the run early (FAIL).
PASS = it ran the full time. Afterwards it asks for tape-measure numbers
(distance, sideways drift), which give the speed at this throttle.

Usage (stop paws-rover.service first):
    python scripts/node1_straight.py                      # dry run: prints the plan, sends nothing
    python scripts/node1_straight.py --drive              # Enter to start
    python scripts/node1_straight.py --drive --seconds 3 --trim -2
"""

import argparse
import sys

import node_kit
from node_kit import Step

PROMPTS = [
    ("distance_m", "Distance it travelled, in metres"),
    ("drift_cm", "Sideways drift at the end, in cm (+ = right of the start line, - = left)"),
]


def make_step(args):
    def step(ctx):
        return Step(args.throttle, args.trim, "CLEAR", f"straight, {max(0.0, args.seconds - ctx.t):.1f} s left")

    return step


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    node_kit.add_common_args(p, seconds=5.0)
    args = p.parse_args()
    node_kit.clamp_args(args)

    print(f"Node 1: straight line at throttle {args.throttle:.2f}, steering {args.trim:+.1f} deg, "
          f"{args.seconds:.1f} s ({'LIVE' if args.drive else 'dry run'})")
    if not args.drive:
        print("Dry run: nothing sent. Add --drive to move the rover. The speed at this throttle is unmeasured, "
              "so the first run tells you how far --seconds goes.")
        return 0

    log = node_kit.RunLog("node1_straight", args)
    link = node_kit.connect(log)
    try:
        node_kit.check_link(link, log)
        node_kit.check_sonar(link, log)
        if log.failed():
            return node_kit.abort_run(log, "start-up check failed: " + ", ".join(log.failed()))
        if not node_kit.wait_for_trigger(args):
            return node_kit.abort_run(log, "aborted before starting")
        result = node_kit.drive(args, link, log, make_step(args),
                                timeout=lambda ctx: ("Completed the straight run", True))
    finally:
        link.close()
    return node_kit.finish_run(args, log, result, PROMPTS)


if __name__ == "__main__":
    sys.exit(main())
