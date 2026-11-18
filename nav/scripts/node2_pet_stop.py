"""Node 2 - straight line, stop when a pet is detected.

Drives straight (like node 1) while the camera looks for a dog or cat. When the
same pet is seen in --confirm-frames frames in a row, the rover stops and the run
ends. Obstacles are ignored here (node 3); only the 50 cm sonar backstop protects it.

PASS  = it stopped on a confirmed pet.
FAIL  = time ran out with no confirmed pet, or the sonar stopped it first.
Also saved: FPS, how many frames saw a pet, the first sighting (time and the
`c=` closeness value, which says how far away the pet was), and the stopping
distance from the sonar when the pet is straight ahead.

By default it stops at the first confirmed sighting. Use --stop-closeness 0.75 to
stop only once the pet is close (obstacle_demo.py's rule).

Usage (stop paws-rover.service first; live view on port 8081):
    python scripts/node2_pet_stop.py                 # dry run: camera + detection only, nothing sent
    python scripts/node2_pet_stop.py --drive         # Enter to start
"""

import argparse
import sys

import node_kit
from node_kit import Step

PROMPTS = [
    ("distance_m", "Distance it travelled, in metres"),
    ("gap_to_pet_cm", "Gap between the rover's front and the pet now, in cm"),
]


class Tally:
    """What the detector has seen so far in this run."""

    def __init__(self):
        self.frames = 0
        self.pet_frames = 0
        self.streak = 0
        self.first_seen = None  # (t, label, conf, closeness)


def make_step(od, model, args, tally, log):
    def step(ctx):
        # An empty obstacle set makes detect() return pets only.
        pets, obstacles = od.detect(model, ctx.frame, args.conf, args.imgsz, set(), args.hfov)
        tally.frames += 1
        if pets:
            tally.pet_frames += 1
            if tally.first_seen is None:
                best = max(pets, key=lambda d: d["conf"])
                tally.first_seen = (round(ctx.t, 2), best["label"], round(best["conf"], 2),
                                    round(best["obstacle"].closeness, 2))
                log.event(ctx.t, f"first sighting: {best['label']} {best['conf']:.0%} c={best['obstacle'].closeness:.2f}")
        qualifying = [d for d in pets if d["obstacle"].closeness >= args.stop_closeness]
        tally.streak = tally.streak + 1 if qualifying else 0
        if tally.streak >= args.confirm_frames:
            best = max(qualifying, key=lambda d: d["conf"])
            text = f"{best['label']} {best['conf']:.0%} c={best['obstacle'].closeness:.2f}"
            return Step(0.0, 0.0, "PET FOUND", text, end=f"Pet found: {text}", ok=True, view=(pets, obstacles))
        return Step(args.throttle, args.trim, "CLEAR", f"straight, pets: {node_kit.summarize(pets)}", view=(pets, obstacles))

    return step


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    node_kit.add_common_args(p, seconds=15.0)
    node_kit.add_vision_args(p)
    p.add_argument("--confirm-frames", type=int, default=3, help="frames in a row that must see the pet (default %(default)s)")
    p.add_argument("--stop-closeness", type=float, default=0.0,
                   help="only count a pet this close (0-1, the c= value); 0 = stop at the first confirmed sighting")
    args = p.parse_args()
    node_kit.clamp_args(args)

    print(f"Node 2: straight line, stop on a pet ({'LIVE' if args.drive else 'dry run'}), "
          f"throttle {args.throttle:.2f}, up to {args.seconds:.0f} s")
    log = node_kit.RunLog("node2_pet_stop", args)
    od, model, camera = node_kit.open_vision(args, log)
    link = node_kit.connect(log) if args.drive else None
    try:
        if link:
            node_kit.check_link(link, log)
            node_kit.check_sonar(link, log)
        node_kit.check_detector(od, model, camera, args, log)
        if log.failed():
            return node_kit.abort_run(log, "start-up check failed: " + ", ".join(log.failed()))
        stream = node_kit.start_view(od, args.stream_port)
        if args.drive and not node_kit.wait_for_trigger(args):
            return node_kit.abort_run(log, "aborted before starting")
        from paws_nav.obstacle_avoidance import AvoidanceParams

        publish = node_kit.make_publish(od, stream, AvoidanceParams(hfov_deg=args.hfov), dry_run=not args.drive)
        tally = Tally()
        result = node_kit.drive(
            args, link, log, make_step(od, model, args, tally, log), camera=camera, publish=publish,
            timeout=lambda ctx: ("Time ran out with no confirmed pet", False))
        log.data["detection"] = {"frames": tally.frames, "pet_frames": tally.pet_frames, "first_seen": tally.first_seen}
    finally:
        camera.close()
        if link:
            link.close()
    return node_kit.finish_run(args, log, result, PROMPTS)


if __name__ == "__main__":
    sys.exit(main())
