"""Shared pieces of the live test nodes (node0_preflight.py .. node3_avoid.py).

Each node does ONE thing on the real rover and saves a result file in
nav/test_runs/. This module holds what they share: the safety rules, the
start-up checks, the trigger, the 10 Hz drive loop and the result log.

There is no heading sensor, so "straight" is open-loop (steering = --trim,
default 0) and it drifts. The run log records how far, so --trim can fix it.

Heavy imports (camera, model) stay out of this file so it can be tested
without them; the nodes that need vision import obstacle_demo themselves.
"""

import json
import sys
import time
from dataclasses import dataclass
from pathlib import Path

SCRIPTS_DIR = Path(__file__).resolve().parent
NAV_DIR = SCRIPTS_DIR.parent
for _p in (str(SCRIPTS_DIR), str(NAV_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from paws_nav import rover_limits  # noqa: E402

RUNS_DIR = NAV_DIR / "test_runs"
PERIOD_S = 0.1  # command rate; the firmware stops the rover after 0.5 s without one
SLOW_CYCLE_S = 0.35  # a vision cycle slower than this risks the 0.5 s firmware timeout


# ---------------------------------------------------------------- arguments

def add_common_args(parser, seconds):
    g = parser.add_argument_group("run")
    g.add_argument("--drive", action="store_true", help="actually move the rover (default: dry run, nothing is sent)")
    g.add_argument("--seconds", type=float, default=seconds, help="how long the run lasts (default %(default)s)")
    g.add_argument("--throttle", type=float, default=rover_limits.MAX_THROTTLE, help="the rover caps it at 0.2")
    g.add_argument("--trim", type=float, default=0.0, help="steering offset in degrees that holds the rover straight (+ = right)")
    g.add_argument("--no-wait", action="store_true", help="skip the Enter key: 5 s countdown then go (for SSH without a keyboard)")
    g.add_argument("--notes", default="", help="free text saved in the result file (e.g. 'carpet, battery full')")


def add_vision_args(parser):
    g = parser.add_argument_group("camera and detector (same meaning as obstacle_demo.py)")
    g.add_argument("--camera-index", type=int, default=None, help="USB webcam instead of the CSI Pi camera")
    g.add_argument("--swap-rb", action="store_true", help="swap red/blue if the live view shows wrong colours")
    g.add_argument("--model-path", default=None, help="default: the repo's yolov8n.pt")
    g.add_argument("--conf", type=float, default=0.35)
    g.add_argument("--imgsz", type=int, default=None)
    g.add_argument("--hfov", type=float, default=66.0)
    g.add_argument("--stream-port", type=int, default=8081, help="live view port (0 disables)")


def clamp_args(args):
    """The firmware caps throttle at 0.2; say so instead of silently getting less."""
    if args.throttle > rover_limits.MAX_THROTTLE:
        print(f"Throttle {args.throttle} is above the rover's cap; using {rover_limits.MAX_THROTTLE}.")
        args.throttle = rover_limits.MAX_THROTTLE
    if abs(args.trim) > rover_limits.MAX_STEERING_DEG:
        sys.exit(f"--trim must be within +/-{rover_limits.MAX_STEERING_DEG:.0f} degrees")


# ---------------------------------------------------------------- result log

class RunLog:
    def __init__(self, node, args, out_dir=RUNS_DIR):
        self.out_dir = Path(out_dir)
        self.node = node
        self.data = {
            "node": node,
            "started": time.strftime("%Y-%m-%d %H:%M:%S"),
            "mode": "LIVE" if getattr(args, "drive", True) else "dry run",
            "args": {k: v for k, v in vars(args).items()},
            "checks": [], "events": [], "samples": [],
        }

    def check(self, name, ok, detail=""):
        """ok: True = pass, False = fail, None = warning. Returns ok."""
        label = {True: "PASS", False: "FAIL", None: "WARN"}[ok]
        print(f"  [{label}] {name}" + (f": {detail}" if detail else ""))
        self.data["checks"].append({"name": name, "result": label, "detail": detail})
        return ok

    def failed(self):
        return [c["name"] for c in self.data["checks"] if c["result"] == "FAIL"]

    def event(self, t, text):
        print(f"{t:6.1f}s  {text}")
        self.data["events"].append([round(t, 2), text])

    def sample(self, t, sonar_cm, throttle, steering, state):
        self.data["samples"].append([round(t, 2), None if sonar_cm is None else round(sonar_cm, 1),
                                     round(throttle, 3), round(steering, 1), state])

    def finish(self, outcome, ok):
        self.data["outcome"] = outcome
        self.data["passed"] = ok

    def save(self):
        self.out_dir.mkdir(parents=True, exist_ok=True)
        path = self.out_dir / f"{time.strftime('%Y%m%d-%H%M%S')}_{self.node}.json"
        path.write_text(json.dumps(self.data, indent=1))
        return path


# ----------------------------------------------------------------- the link

def connect(log):
    """The ESP32 link, or exit with a message that says what to try."""
    try:
        import esp32_link
        return esp32_link.get_link()
    except Exception as e:  # noqa: BLE001 - any failure here means "cannot talk to the rover"
        log.check("ESP32 link", False, f"{e} (is paws-rover.service still running? `sudo systemctl stop paws-rover.service`)")
        log.finish("Could not open the ESP32 link", False)
        print(f"Result file: {log.save()}")
        sys.exit(1)


# ------------------------------------------------------------- start-up checks

def check_link(link, log, wait_s=3.0, clock=time.monotonic, sleep=time.sleep):
    end = clock() + wait_s
    while True:
        motor = link.status().get("motor")
        if motor is not None:
            return log.check("ESP32 telemetry", True, f"flowing (motor={motor})")
        if clock() >= end:
            return log.check("ESP32 telemetry", False, "no MOTOR line from the ESP32 (firmware not running, or wrong port)")
        sleep(0.1)


def check_sonar(link, log, seconds=1.0, sleep=time.sleep):
    readings = []
    for _ in range(max(1, int(seconds / PERIOD_S))):
        readings.append(link.latest_sonar())
        sleep(PERIOD_S)
    good = [r for r in readings if r is not None]
    if not good:
        return log.check("front sonar", False, "no fresh echo at all; the firmware will not drive forward")
    lo, hi, missing = min(good), max(good), len(readings) - len(good)
    detail = f"{len(good)}/{len(readings)} readings, {lo:.0f}-{hi:.0f} cm"
    if missing:
        return log.check("front sonar", False, detail + f", {missing} missing (a dropout makes the rover stop)")
    if lo < rover_limits.SONAR_PAUSE_CM:
        return log.check("front sonar", False, detail + f"; something is closer than {rover_limits.SONAR_PAUSE_CM:.0f} cm ahead")
    if hi - lo > 15:
        return log.check("front sonar", None, detail + "; noisy on a static scene")
    return log.check("front sonar", True, detail)


def check_steering(link, log, ask=input, sleep=time.sleep):
    """Steer right, left, centre with the throttle at zero; the ESP32 must echo each,
    and a person must see the front wheels turn (the echo cannot prove the servo moved)."""
    echoed_ok = True
    for target in (20.0, -20.0, 0.0):
        echoed = None
        for _ in range(10):
            link.send_command(0.0, target)
            sleep(PERIOD_S)
            motor = link.status().get("motor")
            if motor is not None:
                echoed = motor[1]
        if echoed is None or abs(echoed - target) > 1.5:
            echoed_ok = False
    if not echoed_ok:
        return log.check("steering command", False, "the ESP32 did not echo the steering angles (firmware/link problem)")
    try:
        answer = ask("  Did the FRONT wheels turn right, then left, then centre? [y/N] ").strip().lower()
    except EOFError:
        return log.check("steering command", None, "ESP32 echoed it; no keyboard to confirm the wheels moved")
    if answer.startswith("y"):
        return log.check("steering command", True, "ESP32 echoed it and the front wheels moved")
    return log.check("steering command", False, "ESP32 echoed it but the front wheels did not move (servo power/signal/linkage)")


def read_frame(camera, swap_rb=False):
    import numpy as np

    frame = camera.read()
    if swap_rb:
        frame = frame[:, :, ::-1]
    return np.ascontiguousarray(frame)


def check_detector(od, model, camera, args, log, frames=10, clock=time.monotonic):
    try:
        t0 = clock()
        for _ in range(frames):
            od.detect(model, read_frame(camera, args.swap_rb), args.conf, args.imgsz, set(), args.hfov)
        cycle = (clock() - t0) / frames
    except Exception as e:  # noqa: BLE001
        return log.check("camera + detector", False, f"{type(e).__name__}: {e}")
    detail = f"{frames} frames, {1 / cycle:.1f} FPS ({cycle * 1000:.0f} ms each)"
    if cycle > SLOW_CYCLE_S:
        return log.check("camera + detector", None, detail + "; slower than 0.35 s, so the 0.5 s firmware timeout may stop the rover mid-run")
    return log.check("camera + detector", True, detail)


def open_vision(args, log):
    """(od, model, camera) or exit. Imports torch and the camera driver, so it is slow on the first call."""
    try:
        import obstacle_demo as od

        model = od.YOLO(args.model_path or od.DEFAULT_MODEL_PATH)
        camera = od.UsbCamera(args.camera_index) if args.camera_index is not None else od.PiCamera()
        return od, model, camera
    except Exception as e:  # noqa: BLE001
        log.check("camera + detector", False, f"could not start: {type(e).__name__}: {e} "
                  "(only one process can own the camera; stop paws-rover.service)")
        log.finish("Could not start the camera or detector", False)
        print(f"Result file: {log.save()}")
        sys.exit(1)


# ----------------------------------------------------------------- trigger

def wait_for_trigger(args, ask=input, sleep=time.sleep):
    """Returns False if the run should not start."""
    print("\n*** DRIVE MODE: the rover WILL MOVE. Clear the path and keep a hand on the power switch. Ctrl+C stops it. ***")
    try:
        if args.no_wait:
            count = 5
            print(f"Starting in {count} s...")
        else:
            ask("Press Enter to START (Ctrl+C to abort): ")
            count = 3
        for n in range(count, 0, -1):
            print(f"  {n}...")
            sleep(1.0)
    except (KeyboardInterrupt, EOFError):
        print("\nAborted before starting.")
        return False
    return True


# -------------------------------------------------------------- drive loop

@dataclass
class Context:
    t: float
    frame: object
    sonar_cm: object


@dataclass
class Step:
    throttle: float
    steering_deg: float
    state: str = "CLEAR"  # CLEAR / AVOIDING / STOP / PET FOUND also pick the live-view colour
    note: str = ""
    end: object = None  # set to a sentence to end the run
    ok: object = None  # whether ending this way is a pass
    view: object = None  # (pets, obstacles) for the live view


def drive(args, link, log, step_fn, camera=None, publish=None, timeout=None, clock=time.monotonic, sleep=time.sleep):
    """Call step_fn every cycle until it ends the run, time runs out, a safety rule fires or Ctrl+C.

    link is None in a dry run (nothing is sent). timeout(ctx) -> (sentence, ok) says what running
    out of time means for this node. Always ends with a stop command.
    Returns {outcome, ok, seconds, moving_s, frames, fps}.
    """
    t0 = clock()
    last = t0
    moving_s = frames = refused = 0
    fps, fps_t0, fps_n = 0.0, t0, 0
    last_state, last_print, slow_reported = None, -1.0, False
    sonar_at_stop = None  # the newest sonar reading before the stop command
    outcome, ok = None, None
    try:
        while outcome is None:
            cycle_start = clock()
            t = cycle_start - t0
            frame = read_frame(camera, args.swap_rb) if camera else None
            sonar = link.latest_sonar() if link else None
            if sonar is not None:
                sonar_at_stop = sonar
            step = step_fn(Context(t, frame, sonar))

            if step.end is None and t >= args.seconds:
                text, passed = timeout(Context(t, frame, sonar)) if timeout else ("Reached --seconds", True)
                step = Step(0.0, 0.0, "STOP", text, end=text, ok=passed, view=step.view)
            if link and step.end is None and step.throttle > 0:
                problem = rover_limits.forward_blocked_by_sonar(sonar, rover_limits.SONAR_PAUSE_CM)
                if problem:
                    text = f"Stopped by the sonar backstop: {problem}"
                    step = Step(0.0, 0.0, "STOP", text, end=text, ok=False, view=step.view)

            applied = (step.throttle, step.steering_deg)
            if link:
                applied = link.send_command(step.throttle, step.steering_deg)
                refused = refused + 1 if rover_limits.firmware_refused(step.throttle, applied[0]) else 0
                if refused >= rover_limits.REFUSED_LIMIT:
                    step = Step(0.0, 0.0, "STOP", rover_limits.REFUSED_MESSAGE, end=rover_limits.REFUSED_MESSAGE, ok=False)

            now = clock()
            if link and applied[0] > 0:  # a dry run sends nothing, so it never counts as moving
                moving_s += now - last
            last = now
            frames += 1
            fps_n += 1
            if now - fps_t0 >= 2.0:
                fps, fps_t0, fps_n = fps_n / (now - fps_t0), now, 0
            log.sample(t, sonar, applied[0], applied[1], step.state)
            if step.state != last_state:
                log.event(t, f"{step.state}: {step.note}")
                last_state, last_print = step.state, t
            elif t - last_print >= 1.0:
                print(f"{t:6.1f}s  {step.state:<9} {step.note} | sonar {'-' if sonar is None else f'{sonar:.0f} cm'}")
                last_print = t
            if publish:
                try:
                    publish(frame, step, fps)
                except Exception as e:  # noqa: BLE001 - the live view must never stop a run
                    print(f"(live view error: {e})")
            if now - cycle_start > SLOW_CYCLE_S and not slow_reported:
                log.event(t, f"slow cycle ({(now - cycle_start) * 1000:.0f} ms); the firmware stops the rover after 500 ms without a command")
                slow_reported = True
            if step.end is not None:
                outcome, ok = step.end, step.ok
            else:
                sleep(max(0.0, PERIOD_S - (clock() - cycle_start)))
    except KeyboardInterrupt:
        outcome, ok = "Interrupted by the user (Ctrl+C)", None
    except Exception as e:  # noqa: BLE001 - a lost link or camera must still end in a stop and a saved result
        outcome, ok = f"Error during the run: {type(e).__name__}: {e}", False
    finally:
        if link:
            for _ in range(3):
                try:
                    link.send_command(0.0, 0.0)
                except Exception:  # noqa: BLE001 - the firmware's own 0.5 s timeout is the backstop
                    break
                sleep(0.05)
    result = {"outcome": outcome, "ok": ok, "seconds": round(clock() - t0, 2), "moving_s": round(moving_s, 2),
              "frames": frames, "fps": round(fps, 1)}
    if link and moving_s > 0:
        # Stopping distance for free when something is ahead: sonar at the stop command vs once it has settled.
        sleep(1.0)
        after = link.latest_sonar()
        result["sonar_at_stop_cm"] = None if sonar_at_stop is None else round(sonar_at_stop, 1)
        result["sonar_after_stop_cm"] = None if after is None else round(after, 1)
        if sonar_at_stop is not None and after is not None:
            result["rollout_cm"] = round(sonar_at_stop - after, 1)  # how much closer it got after the stop command
    return result


# ------------------------------------------------------------ result handling

def ask_measurements(log, result, prompts, ask=input):
    """Tape-measure numbers after a LIVE run; Enter skips. prompts: [(key, question), ...]."""
    answers = {}
    for key, question in prompts:
        try:
            raw = ask(f"  {question} (Enter to skip): ").strip()
        except EOFError:
            break
        if not raw:
            continue
        try:
            answers[key] = float(raw)
        except ValueError:
            answers[key] = raw
    if answers:
        log.data["measured"] = answers
        distance = answers.get("distance_m")
        if isinstance(distance, float) and result["moving_s"] > 0:
            speed = distance / result["moving_s"]
            log.data["measured"]["speed_m_per_s"] = round(speed, 3)
            print(f"  -> speed at throttle {log.data['args'].get('throttle')}: {speed:.2f} m/s over {result['moving_s']:.1f} s of motion")
    return answers


def finish_run(args, log, result, prompts=(), ask=input):
    """Print the verdict, take measurements after a live run, save the file, return the exit code."""
    ok = result["ok"]
    label = {True: "PASS", False: "FAIL", None: "NOT SCORED"}[ok]
    detail = f"{result['seconds']:.1f} s, {result['moving_s']:.1f} s moving" if args.drive else "dry run, nothing was sent"
    print(f"\nRESULT: {label} - {result['outcome']} ({detail})")
    log.data["result"] = result
    log.finish(result["outcome"], ok)
    if args.drive and prompts:
        print("\nMeasure now (tape measure), then answer:")
        ask_measurements(log, result, prompts, ask)
        try:
            note = ask("  Anything odd you saw? (Enter to skip): ").strip()
            if note:
                log.data["observed"] = note
        except EOFError:
            pass
    print(f"Result file: {log.save()}")
    return 0 if ok else 1


def abort_run(log, reason):
    """A start-up check failed: say so, save the file, return the exit code."""
    print(f"\nNot starting: {reason}")
    log.finish(reason, False)
    print(f"Result file: {log.save()}")
    return 1


def start_view(od, port):
    """Live view on the Pi (same page as obstacle_demo.py); None if disabled."""
    if not port:
        return None
    stream = od.FrameStream()
    od.start_stream_server(stream, port)
    print(f"Live view: http://<this Pi's IP>:{port}  (find the IP with `hostname -I`)")
    return stream


def make_publish(od, stream, params, dry_run):
    if stream is None:
        return None
    from paws_nav.obstacle_avoidance import AvoidanceCommand

    def publish(frame, step, fps):
        pets, obstacles = step.view or ([], [])
        command = AvoidanceCommand(step.throttle, step.steering_deg, step.state, step.note)
        stream.publish(od.to_jpeg(od.annotate(frame, pets, obstacles, command, params, fps, dry_run=dry_run)))

    return publish


def summarize(dets):
    return ", ".join(f"{d['label']} {d['conf']:.2f} c={d['obstacle'].closeness:.2f}" for d in dets) or "none"
