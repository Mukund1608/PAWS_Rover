"""Node 3 - straight line, then manoeuvre past an obstacle when the camera sees it.

Drives straight (like node 1). The camera looks for obstacles (chairs, people, boxes
in COCO's list...). When one gets close enough it steers toward the clear gap, slowly,
then goes straight again. The run ends --after-pass-s seconds after the path is clear
again. It does NOT steer back to the original line (swerve-and-rejoin is a later build),
so measure how far off the line it ends up.

PASS  = it swerved, got past, and the path was clear again.
FAIL  = it stopped (too close, or no gap in view), the sonar backstop fired (the
        camera did not react in time), or no obstacle was ever seen.
The camera cannot see walls or anything outside COCO's classes: use a chair or a person.

Steering is checked first (the front wheels must turn). Tune --near-start from the
`c=` values on the live view: it is the closeness at which the rover starts to react.

Usage (stop paws-rover.service first; live view on port 8081):
    python scripts/node3_avoid.py                    # dry run: camera + decisions only, nothing sent
    python scripts/node3_avoid.py --drive            # Enter to start
"""

import argparse
import sys

import node_kit
from node_kit import Step

PROMPTS = [
    ("distance_m", "Distance it travelled, in metres"),
    ("touched", "Did it touch the obstacle? (y/n)"),
    ("closest_gap_cm", "Closest gap to the obstacle, in cm (estimate)"),
    ("end_offset_cm", "Sideways distance from the original line at the end, in cm"),
]


class Progress:
    def __init__(self):
        self.avoided = False
        self.clear_since = None
        self.first_seen = None
        self.frames = 0
        self.obstacle_frames = 0


def timeout_result(progress):
    """What running out of time means: (sentence, passed)."""
    if not progress.avoided:
        return "Time ran out and no obstacle was ever close enough to react to (is it in the camera's view?)", False
    if progress.clear_since is None:
        return "Time ran out while still swerving", False
    return "Time ran out after swerving (path was clear again)", True


def make_step(od, model, args, avoider, progress, log, classes):
    def step(ctx):
        pets, obstacles = od.detect(model, ctx.frame, args.conf, args.imgsz, classes, args.hfov)
        progress.frames += 1
        if obstacles:
            progress.obstacle_frames += 1
            if progress.first_seen is None:
                best = max(obstacles, key=lambda d: d["obstacle"].closeness)
                progress.first_seen = (round(ctx.t, 2), best["label"], round(best["obstacle"].closeness, 2))
                log.event(ctx.t, f"first sighting: {best['label']} c={best['obstacle'].closeness:.2f}")
        command = avoider.update([d["obstacle"] for d in obstacles])
        view = (pets, obstacles)
        if command.state == "STOP":
            return Step(0.0, 0.0, "STOP", command.reason, end=f"Stopped: {command.reason}", ok=False, view=view)
        if command.state == "AVOIDING":
            progress.avoided = True
            progress.clear_since = None
            return Step(command.throttle, command.steering_deg, "AVOIDING", command.reason, view=view)
        if progress.avoided:
            progress.clear_since = ctx.t if progress.clear_since is None else progress.clear_since
            if ctx.t - progress.clear_since >= args.after_pass_s:
                return Step(0.0, 0.0, "CLEAR", "past the obstacle", end="Obstacle passed", ok=True, view=view)
        return Step(args.throttle, args.trim, "CLEAR", f"straight, obstacles: {node_kit.summarize(obstacles)}", view=view)

    return step


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    node_kit.add_common_args(p, seconds=20.0)
    node_kit.add_vision_args(p)
    p.add_argument("--obstacle-classes", default=None, help="comma-separated COCO names (default: obstacle_demo.py's list)")
    p.add_argument("--near-start", type=float, default=0.62, help="closeness where an obstacle starts to matter")
    p.add_argument("--near-stop", type=float, default=0.85, help="closeness where one dead ahead forces a stop")
    p.add_argument("--slow-factor", type=float, default=0.75, help="throttle multiplier while swerving (0.75 of 0.2 = 0.15)")
    p.add_argument("--after-pass-s", type=float, default=2.0, help="seconds of clear path after swerving that count as 'past'")
    args = p.parse_args()
    node_kit.clamp_args(args)
    if args.near_stop <= args.near_start:
        p.error("--near-stop must be greater than --near-start")

    print(f"Node 3: straight line, swerve around obstacles ({'LIVE' if args.drive else 'dry run'}), "
          f"throttle {args.throttle:.2f}, up to {args.seconds:.0f} s")
    log = node_kit.RunLog("node3_avoid", args)
    od, model, camera = node_kit.open_vision(args, log)
    link = node_kit.connect(log) if args.drive else None
    try:
        if link:
            node_kit.check_link(link, log)
            node_kit.check_sonar(link, log)
            node_kit.check_steering(link, log)
        node_kit.check_detector(od, model, camera, args, log)
        if log.failed():
            return node_kit.abort_run(log, "start-up check failed: " + ", ".join(log.failed()))
        stream = node_kit.start_view(od, args.stream_port)
        if args.drive and not node_kit.wait_for_trigger(args):
            return node_kit.abort_run(log, "aborted before starting")

        from paws_nav.obstacle_avoidance import AvoidanceParams, ObstacleAvoider

        params = AvoidanceParams(hfov_deg=args.hfov, near_start=args.near_start, near_stop=args.near_stop,
                                 cruise_throttle=args.throttle, slow_factor=args.slow_factor)
        classes = {c.strip() for c in (args.obstacle_classes or od.DEFAULT_OBSTACLE_CLASSES).split(",") if c.strip()}
        progress = Progress()
        publish = node_kit.make_publish(od, stream, params, dry_run=not args.drive)

        result = node_kit.drive(
            args, link, log, make_step(od, model, args, ObstacleAvoider(params), progress, log, classes),
            camera=camera, publish=publish, timeout=lambda ctx: timeout_result(progress))
        log.data["detection"] = {"frames": progress.frames, "obstacle_frames": progress.obstacle_frames,
                                 "first_seen": progress.first_seen, "swerved": progress.avoided}
    finally:
        camera.close()
        if link:
            link.close()
    return node_kit.finish_run(args, log, result, PROMPTS)


if __name__ == "__main__":
    sys.exit(main())
