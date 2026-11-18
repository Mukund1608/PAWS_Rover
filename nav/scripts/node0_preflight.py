"""Node 0 - preflight: is the rover ready for nodes 1-3?

Checks, in order: ESP32 telemetry, front sonar, steering (the front wheels must
turn; a person confirms), camera + detector speed. Nothing drives: the steering
check moves only the servo. Run it at the start of every session.

Stop the dashboard first: `sudo systemctl stop paws-rover.service` (it owns the
serial port and the camera).

Usage:
    python scripts/node0_preflight.py
    python scripts/node0_preflight.py --no-camera     # skip the camera and detector check
    python scripts/node0_preflight.py --no-steer      # skip the steering check
"""

import argparse
import sys

import node_kit


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--no-camera", action="store_true")
    p.add_argument("--no-steer", action="store_true")
    node_kit.add_vision_args(p)
    args = p.parse_args()
    args.drive = True  # always talks to the real rover

    log = node_kit.RunLog("node0_preflight", args)
    print("Node 0: preflight checks")
    link = node_kit.connect(log)
    camera = None
    try:
        node_kit.check_link(link, log)
        node_kit.check_sonar(link, log)
        if not args.no_steer:
            node_kit.check_steering(link, log)
        if not args.no_camera:
            od, model, camera = node_kit.open_vision(args, log)
            node_kit.check_detector(od, model, camera, args, log)
    finally:
        if camera:
            camera.close()
        link.close()

    failed = log.failed()
    outcome = "Ready for nodes 1-3" if not failed else "Not ready: " + ", ".join(failed)
    print(f"\nRESULT: {'PASS' if not failed else 'FAIL'} - {outcome}")
    log.finish(outcome, not failed)
    print(f"Result file: {log.save()}")
    return 0 if not failed else 1


if __name__ == "__main__":
    sys.exit(main())
