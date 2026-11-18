"""Lawnmower-style circuit AND camera pet/obstacle detection, in one run.

One process owns the camera, runs the COCO YOLO model every frame (the same
detection and decision code as obstacle_demo.py), and plays the open-loop
lawnmower plan from lawnmower_circuit.py at the same time. The front sonar
is read too, but only as one more reason to wait (below); the ESP32 firmware
enforces its own 40 cm limit regardless.

What it does with the detections:
  - Path clear: the plan keeps running.
  - Obstacle ahead (it would swerve or stop in obstacle_demo.py): the rover
    STOPS, and the plan's clock is paused with it. When the path clears, the
    plan carries on from exactly where it stopped. It does not swerve,
    because the plan is open-loop (timed commands, no position feedback)
    and a detour would leave the rest of the pattern in the wrong place.
  - Sonar: with --drive, a missing sonar echo or something within 50 cm ahead
    also pauses the rover the same way. The firmware zeroes forward throttle
    below 40 cm or with no fresh echo, so the script waits instead of letting
    the plan's clock run on a rover that is not moving. It will not start
    without a working sonar.
  - Blocked for longer than --max-wait-s (an obstacle that never moves, such
    as a chair): it gives up, stops, and ends the run.
  - A pet gets close: it stops and ends the run ("pet found").

Default is a DRY RUN: the camera, detection and the plan's clock all run and
the live view shows what it would do, but no motor command is sent (the
ESP32 doesn't need to be connected). Add --drive to move the rover.

The camera can only be opened by one process at a time: stop the team
interface (or anything else holding the camera) first.

Blind spots, read before driving: the camera model only knows COCO
classes, so it will NOT see walls, boxes, cones, trees or rocks, and the
rover will drive into them. The plan is open-loop, so its path drifts, and
every timing is an untuned guess (see lawnmower_circuit.py), and
the rover caps throttle at 0.2 (the timings were guessed at 0.3). Use furniture
and people as the obstacles, a clear area, and a hand on the power switch.

Usage:
    python scripts/later_tests/lawnmower_with_detection.py                    # dry run, live view on :8081
    python scripts/later_tests/lawnmower_with_detection.py --strips 2 --drive # drive a short version
"""

import argparse
import socket
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # nav/scripts: obstacle_demo, motor_driver, ...
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # nav: paws_nav

import lawnmower_circuit
import obstacle_demo as od
from paws_nav import rover_limits
from paws_nav.obstacle_avoidance import AvoidanceCommand, AvoidanceParams, ObstacleAvoider

MAX_DT_S = 0.3  # a stall must not advance the plan's clock faster than the motors really ran

od.STATE_COLOURS.setdefault("RUNNING", (60, 220, 90))
od.STATE_COLOURS.setdefault("PAUSED", (255, 70, 70))


def wait_for_sonar(link, timeout_s):
    """The first fresh sonar reading, or None if none arrives within timeout_s."""
    end = time.monotonic() + timeout_s
    while True:
        cm = link.latest_sonar()
        if cm is not None or time.monotonic() >= end:
            return cm
        time.sleep(0.1)


class PlanRunner:
    """Steps through a lawnmower plan on a clock that only advances when told to."""

    def __init__(self, plan):
        self.plan = plan
        self.index = 0
        self.remaining_s = plan[0][3] if plan else 0.0
        self.consumed_s = 0.0
        self.total_s = sum(step[3] for step in plan)

    @property
    def done(self):
        return self.index >= len(self.plan)

    def current(self):
        name, throttle, steering_deg, _duration = self.plan[self.index]
        return name, throttle, steering_deg

    def advance(self, dt):
        """Consume dt seconds of the plan, moving on as segments finish."""
        while dt > 0 and not self.done:
            used = min(dt, self.remaining_s)
            self.remaining_s -= used
            self.consumed_s += used
            dt -= used
            if self.remaining_s <= 1e-9:
                self.index += 1
                if not self.done:
                    self.remaining_s = self.plan[self.index][3]


def parse_args():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = p.add_argument_group("lawnmower plan (same meaning as lawnmower_circuit.py)")
    g.add_argument("--strips", type=int, default=4)
    g.add_argument("--strip-s", type=float, default=3.0)
    g.add_argument("--turn-s", type=float, default=1.5, help="UNTUNED guess: seconds at full lock per 90 degrees")
    g.add_argument("--spacing-s", type=float, default=0.0)
    g.add_argument("--throttle", type=float, default=rover_limits.MAX_THROTTLE, help="the rover caps throttle at 0.2")
    g.add_argument("--steer", type=float, default=30.0)
    g.add_argument("--first-turn", choices=("left", "right"), default="left")
    d = p.add_argument_group("detection (same meaning as obstacle_demo.py)")
    d.add_argument("--camera-index", type=int, default=None, help="use a USB webcam instead of the CSI Pi camera")
    d.add_argument("--swap-rb", action="store_true", help="swap red/blue if the live view shows wrong colours")
    d.add_argument("--model-path", default=od.DEFAULT_MODEL_PATH)
    d.add_argument("--conf", type=float, default=0.35)
    d.add_argument("--imgsz", type=int, default=None)
    d.add_argument("--obstacle-classes", default=od.DEFAULT_OBSTACLE_CLASSES)
    d.add_argument("--hfov", type=float, default=66.0)
    d.add_argument("--near-start", type=float, default=0.62, help="closeness where an obstacle makes it pause")
    d.add_argument("--near-stop", type=float, default=0.85)
    d.add_argument("--pet-stop-closeness", type=float, default=0.75, help="closeness where a pet ends the run")
    r = p.add_argument_group("run control")
    r.add_argument("--drive", action="store_true", help="actually send motor commands (default is a dry run)")
    r.add_argument("--max-wait-s", type=float, default=15.0, help="give up if blocked this long")
    r.add_argument("--max-seconds", type=float, default=300.0, help="hard cap on the whole run")
    r.add_argument("--stream-port", type=int, default=8081, help="live view port (0 disables)")
    r.add_argument("--verbose", action="store_true", help="print a status line every frame")
    args = p.parse_args()
    if args.near_stop <= args.near_start:
        p.error("--near-stop must be greater than --near-start")
    return args


def main():
    args = parse_args()
    if args.throttle > rover_limits.MAX_THROTTLE:
        print(f"Throttle {args.throttle} is above the rover's cap; using {rover_limits.MAX_THROTTLE}.")
        args.throttle = rover_limits.MAX_THROTTLE
    plan = lawnmower_circuit.build_plan(
        args.strips, args.strip_s, args.turn_s, args.spacing_s, args.throttle, args.steer, args.first_turn
    )
    runner = PlanRunner(plan)
    obstacle_classes = {c.strip() for c in args.obstacle_classes.split(",") if c.strip()}
    params = AvoidanceParams(hfov_deg=args.hfov, near_start=args.near_start, near_stop=args.near_stop, cruise_throttle=args.throttle)

    print(f"Lawnmower plan: {args.strips} strips, about {runner.total_s:.1f} s of driving "
          f"({'LIVE' if args.drive else 'dry run'})")
    for name, throttle, steering, duration in plan:
        print(f"  {name:<28} throttle {throttle:.2f}  steering {steering:+5.1f}  for {duration:.1f} s")

    model = od.YOLO(args.model_path)
    print(f"Loaded YOLO model from {args.model_path} (torch threads: {od.torch.get_num_threads()})")

    motor_driver = None
    link = None
    if args.drive:
        import motor_driver as motor_driver_module

        link = motor_driver_module.esp32_link.get_link()  # fail fast, with a clear message, if the ESP32 isn't reachable
        sonar_cm = wait_for_sonar(link, 3.0)
        problem = rover_limits.forward_blocked_by_sonar(sonar_cm)
        if problem:
            sys.exit(f"Not starting: {problem}. The firmware will not drive forward in this state "
                     "(check `python scripts/esp32_link.py`).")
        print(f"Front sonar: {sonar_cm:.0f} cm clear.")
        motor_driver = motor_driver_module

    def send(throttle, steering_deg):
        """Send one command; returns the (throttle, steering) the rover applied."""
        if motor_driver:
            return motor_driver.send_motor_command(throttle, steering_deg, verbose=False)
        return throttle, steering_deg

    def pause(reason, now, progress):
        nonlocal blocked_since, moving_last, outcome
        blocked_since = blocked_since if blocked_since is not None else now
        waited = now - blocked_since
        send(0.0, 0.0)
        moving_last = False
        if waited > args.max_wait_s:
            outcome = f"Blocked for more than {args.max_wait_s:.0f} s ({reason}) after {progress}"
        return AvoidanceCommand(0.0, 0.0, "PAUSED", f"{reason} (waited {waited:.0f}s; {progress})")

    stream = None
    if args.stream_port:
        stream = od.FrameStream()
        od.start_stream_server(stream, args.stream_port)
        print(f"Live view: http://<this Pi's IP>:{args.stream_port}   (find the IP with `hostname -I`; this host is {socket.gethostname()})")

    camera = od.UsbCamera(args.camera_index) if args.camera_index is not None else od.PiCamera()
    avoider = ObstacleAvoider(params)

    if args.drive:
        print("\n*** DRIVE MODE: the rover WILL MOVE. Camera only: it cannot see walls, boxes, cones or anything "
              "outside the obstacle list, and the plan is open-loop. ***")
        print("*** Clear area, a hand on the power switch. Ctrl+C stops it. ***")
        for n in (3, 2, 1):
            print(f"starting in {n}...")
            time.sleep(1.0)
    else:
        print("DRY RUN: no motor commands will be sent. Add --drive to move the rover.")

    start = time.time()
    last = time.monotonic()
    moving_last = False  # the plan's clock only runs while the rover was actually told to move
    blocked_since = None
    fps_t0, fps_frames, fps = start, 0, 0.0
    last_state, last_print = None, 0.0
    outcome = "Reached --max-seconds"
    try:
        while time.time() - start < args.max_seconds:
            frame = camera.read()
            if args.swap_rb:
                frame = frame[:, :, ::-1]
            frame = np.ascontiguousarray(frame)

            now = time.monotonic()
            dt = min(now - last, MAX_DT_S)
            last = now
            if moving_last:
                runner.advance(dt)
            if runner.done:
                outcome = "Circuit complete"
                break

            try:
                pets, obstacles = od.detect(model, frame, args.conf, args.imgsz, obstacle_classes, args.hfov)
                verdict = od.decide(avoider, pets, obstacles, args.pet_stop_closeness)
            except Exception as e:
                print(f"Detection error ({e}) -- pausing this cycle")
                send(0.0, 0.0)
                moving_last = False
                continue

            progress = f"{runner.consumed_s:.0f}/{runner.total_s:.0f} s of plan"
            if verdict.state == "PET FOUND":
                send(0.0, 0.0)
                display = AvoidanceCommand(0.0, 0.0, "PET FOUND", f"{verdict.reason}; run ended ({progress})")
                outcome = f"Pet found ({verdict.reason}) after {progress}"
            elif verdict.state in ("AVOIDING", "STOP"):
                display = pause(verdict.reason, now, progress)
            elif link and (sonar_problem := rover_limits.forward_blocked_by_sonar(link.latest_sonar(), rover_limits.SONAR_PAUSE_CM)):
                display = pause(sonar_problem, now, progress)
            else:
                name, throttle, steering = runner.current()
                applied_throttle, _ = send(throttle, steering)
                if rover_limits.firmware_refused(throttle, applied_throttle):
                    display = pause("the ESP32 refused forward motion (sonar)", now, progress)
                else:
                    blocked_since = None
                    moving_last = True
                    display = AvoidanceCommand(throttle, steering, "RUNNING", f"{name}, {runner.remaining_s:.1f} s left ({progress})")

            fps_frames += 1
            t = time.time()
            if t - fps_t0 >= 2.0:
                fps, fps_t0, fps_frames = fps_frames / (t - fps_t0), t, 0
            if args.verbose or display.state != last_state or t - last_print >= 1.0:
                print(f"{time.strftime('%H:%M:%S')} {display.state:<9} {display.reason} | "
                      f"pets: {od.summarize(pets)} | obstacles: {od.summarize(obstacles)} | {fps:.1f} FPS")
                last_state, last_print = display.state, t
            if stream:
                stream.publish(od.to_jpeg(od.annotate(frame, pets, obstacles, display, params, fps, dry_run=not args.drive)))

            if display.state == "PET FOUND" or outcome.startswith("Blocked"):
                break
        print(f"\n{outcome}.")
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        if motor_driver:
            motor_driver.stop()
        camera.close()
        print("Stopped.")


if __name__ == "__main__":
    main()
