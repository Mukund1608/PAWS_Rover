"""Tests for the live test nodes, against a fake rover and a fake detector (no hardware, no camera).

The fake rover applies the same forward-sonar interlock as the real firmware
(forward throttle is zeroed with no fresh echo >= 40 cm), so these tests would
catch a node that relies on motion the firmware would refuse.
"""

import json
import os
import sys
import tempfile
from argparse import Namespace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

import node2_pet_stop  # noqa: E402
import node3_avoid  # noqa: E402
import node_kit  # noqa: E402
from node_kit import Step  # noqa: E402
from paws_nav.obstacle_avoidance import AvoidanceParams, Obstacle, ObstacleAvoider  # noqa: E402


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class FakeLink:
    """Records every command; zeroes forward motion like the firmware's sonar interlock."""

    def __init__(self, clock, sonar=lambda t: 200.0, echo=True, refuse=False, telemetry=True):
        self.clock, self.sonar, self.echo, self.refuse, self.telemetry = clock, sonar, echo, refuse, telemetry
        self.sent = []
        self.motor = (0.0, 0.0)

    def latest_sonar(self):
        return self.sonar(self.clock.now)

    def status(self):
        return {"motor": self.motor if self.telemetry else None}

    def send_command(self, throttle, steering):
        throttle = max(-0.2, min(0.2, throttle))
        sonar = self.latest_sonar()
        if throttle > 0 and (self.refuse or sonar is None or sonar < 40):
            throttle = steering = 0.0
        self.sent.append((throttle, steering))
        if self.echo:
            self.motor = (throttle, steering)
        return throttle, steering


def make_args(**over):
    base = dict(drive=True, seconds=2.0, throttle=0.2, trim=0.0, swap_rb=False, notes="")
    base.update(over)
    return Namespace(**base)


def quiet_log(name="t"):
    return node_kit.RunLog(name, make_args(), out_dir=tempfile.mkdtemp())


def run(args, link, step_fn, clock, timeout=None):
    return node_kit.drive(args, link, quiet_log(), step_fn, timeout=timeout, clock=clock, sleep=clock.sleep)


def straight(args):
    return lambda ctx: Step(args.throttle, args.trim, "CLEAR", "straight")


# ------------------------------------------------------------ the drive loop

def test_straight_run_completes_and_ends_with_a_stop():
    clock = FakeClock()
    args = make_args(seconds=2.0)
    link = FakeLink(clock)
    result = run(args, link, straight(args), clock, timeout=lambda c: ("Completed the straight run", True))
    assert result["ok"] is True and result["outcome"] == "Completed the straight run"
    assert 1.8 <= result["moving_s"] <= 2.2
    assert link.sent[-1] == (0.0, 0.0)
    assert max(t for t, _ in link.sent) <= 0.2
    assert 18 <= sum(1 for t, _ in link.sent if t > 0) <= 22  # about 10 commands a second


def test_trim_is_sent_as_the_steering():
    clock = FakeClock()
    args = make_args(seconds=1.0, trim=-3.0)
    link = FakeLink(clock)
    run(args, link, straight(args), clock)
    assert all(s == -3.0 for t, s in link.sent if t > 0)


def test_sonar_backstop_ends_the_run_early():
    clock = FakeClock()
    args = make_args(seconds=5.0)
    link = FakeLink(clock, sonar=lambda t: 200.0 if t < 1.0 else 45.0)
    result = run(args, link, straight(args), clock)
    assert result["ok"] is False and "sonar backstop" in result["outcome"]
    assert result["seconds"] < 1.5
    assert link.sent[-1] == (0.0, 0.0)


def test_missing_sonar_also_stops_the_run():
    clock = FakeClock()
    args = make_args(seconds=5.0)
    link = FakeLink(clock, sonar=lambda t: 200.0 if t < 0.5 else None)
    result = run(args, link, straight(args), clock)
    assert result["ok"] is False and "no fresh sonar echo" in result["outcome"]


def test_firmware_refusal_ends_the_run():
    clock = FakeClock()
    args = make_args(seconds=5.0)
    link = FakeLink(clock, refuse=True)
    result = run(args, link, straight(args), clock)
    assert result["ok"] is False and "not applying forward throttle" in result["outcome"]
    assert result["seconds"] < 1.0  # gave up after REFUSED_LIMIT cycles, not at --seconds


def test_dry_run_sends_nothing_and_still_times_out():
    clock = FakeClock()
    args = make_args(drive=False, seconds=1.0)
    result = run(args, None, straight(args), clock, timeout=lambda c: ("done", True))
    assert result["ok"] is True and result["frames"] >= 9


def test_a_step_can_end_the_run_with_a_verdict():
    clock = FakeClock()
    args = make_args(seconds=10.0)
    link = FakeLink(clock)

    def step(ctx):
        if ctx.t >= 1.0:
            return Step(0.0, 0.0, "PET FOUND", "dog", end="Pet found: dog", ok=True)
        return Step(0.2, 0.0)

    result = run(args, link, step, clock)
    assert result["ok"] is True and result["outcome"] == "Pet found: dog"
    assert link.sent[-1] == (0.0, 0.0)


def test_rollout_is_measured_from_the_sonar_around_the_stop():
    clock = FakeClock()
    args = make_args(seconds=1.0)
    link = FakeLink(clock, sonar=lambda t: 120.0 if t < 1.5 else 110.0)  # still rolling toward it after the stop at 1.0 s
    result = run(args, link, straight(args), clock, timeout=lambda c: ("done", True))
    assert result["sonar_at_stop_cm"] == 120.0 and result["sonar_after_stop_cm"] == 110.0
    assert result["rollout_cm"] == 10.0


def test_a_lost_link_ends_the_run_with_a_result_instead_of_a_crash():
    clock = FakeClock()
    args = make_args(seconds=5.0)
    link = FakeLink(clock)
    real_send = link.send_command

    def flaky(throttle, steering):
        if clock.now > 0.5 and throttle > 0:
            raise RuntimeError("ESP32 disconnected; reopen the link")
        return real_send(throttle, steering)

    link.send_command = flaky
    result = run(args, link, straight(args), clock)
    assert result["ok"] is False and "ESP32 disconnected" in result["outcome"]


def test_ctrl_c_still_stops_the_rover():
    clock = FakeClock()
    args = make_args(seconds=5.0)
    link = FakeLink(clock)

    def step(ctx):
        if ctx.t > 0.5:
            raise KeyboardInterrupt
        return Step(0.2, 0.0)

    result = run(args, link, step, clock)
    assert result["ok"] is None and "Ctrl+C" in result["outcome"]
    assert link.sent[-1] == (0.0, 0.0)


# ------------------------------------------------------------ start-up checks

def test_link_check():
    clock = FakeClock()
    assert quiet_log().check("x", True) is True
    assert node_kit.check_link(FakeLink(clock), quiet_log(), clock=clock, sleep=clock.sleep) is True
    assert node_kit.check_link(FakeLink(clock, telemetry=False), quiet_log(), clock=clock, sleep=clock.sleep) is False


def test_sonar_check_catches_missing_close_and_noisy_readings():
    clock = FakeClock()
    check = lambda fn: node_kit.check_sonar(FakeLink(clock, sonar=fn), quiet_log(), sleep=clock.sleep)
    assert check(lambda t: 150.0) is True
    assert check(lambda t: None) is False  # no echo at all
    assert check(lambda t: None if int(t * 10) % 4 == 0 else 150.0) is False  # dropouts
    assert check(lambda t: 45.0) is False  # something right in front
    assert check(lambda t: 100.0 + 40 * (int(t * 10) % 2)) is None  # warning: noisy


def test_steering_check():
    clock = FakeClock()
    check = lambda link, answer: node_kit.check_steering(link, quiet_log(), ask=lambda prompt: answer, sleep=clock.sleep)
    assert check(FakeLink(clock), "y") is True
    assert check(FakeLink(clock), "n") is False  # the echo is fine but the wheels did not move
    assert check(FakeLink(clock, echo=False), "y") is False  # the ESP32 never echoed the angles

    def no_keyboard(prompt):
        raise EOFError

    assert node_kit.check_steering(FakeLink(clock), quiet_log(), ask=no_keyboard, sleep=clock.sleep) is None


def test_clamp_args():
    args = make_args(throttle=0.5, trim=2.0)
    node_kit.clamp_args(args)
    assert args.throttle == 0.2
    try:
        node_kit.clamp_args(make_args(trim=45.0))
    except SystemExit:
        return
    raise AssertionError("an out-of-range --trim should exit")


# ------------------------------------------------------------ result handling

def test_result_file_and_measurements():
    out = tempfile.mkdtemp()
    log = node_kit.RunLog("node1_straight", make_args(), out_dir=out)
    log.check("front sonar", True, "ok")
    result = {"outcome": "Completed the straight run", "ok": True, "seconds": 5.2, "moving_s": 5.0, "frames": 52, "fps": 10.0}
    answers = iter(["2.5", "-8", ""])
    code = node_kit.finish_run(make_args(), log, result, prompts=[("distance_m", "d"), ("drift_cm", "x")],
                               ask=lambda prompt: next(answers))
    assert code == 0
    saved = json.loads(next(Path(out).glob("*node1_straight.json")).read_text())
    assert saved["passed"] is True and saved["measured"]["distance_m"] == 2.5
    assert saved["measured"]["drift_cm"] == -8.0 and saved["measured"]["speed_m_per_s"] == 0.5
    assert saved["checks"][0]["name"] == "front sonar"


def test_failed_run_returns_nonzero_and_dry_run_asks_nothing():
    log = quiet_log()
    bad = {"outcome": "Stopped", "ok": False, "seconds": 1.0, "moving_s": 0.5, "frames": 10, "fps": 10.0}
    assert node_kit.finish_run(make_args(), log, bad, prompts=[], ask=lambda p: "") == 1

    def explode(prompt):
        raise AssertionError("a dry run must not ask for measurements")

    ok = dict(bad, ok=True)
    assert node_kit.finish_run(make_args(drive=False), quiet_log(), ok, prompts=[("a", "b")], ask=explode) == 0


# --------------------------------------------------------- node 2: pet stop

def det(label, conf, closeness, left=-5.0, right=5.0):
    return {"label": label, "conf": conf, "box": (0, 0, 10, 10), "obstacle": Obstacle(left, right, closeness, label)}


class ScriptedOd:
    """Stands in for obstacle_demo: detect() returns the next scripted (pets, obstacles)."""

    def __init__(self, frames):
        self.frames = list(frames)
        self.calls = 0

    def detect(self, model, frame, conf, imgsz, classes, hfov):
        pets, obstacles = self.frames[min(self.calls, len(self.frames) - 1)]
        self.calls += 1
        return list(pets), list(obstacles)


def pet_args(**over):
    values = dict(conf=0.35, imgsz=None, hfov=66.0, confirm_frames=3, stop_closeness=0.0)
    values.update(over)
    return make_args(**values)


def pet_step(frames, **over):
    args = pet_args(**over)
    return args, node2_pet_stop.make_step(ScriptedOd(frames), None, args, node2_pet_stop.Tally(), quiet_log())


def test_pet_stops_after_confirm_frames_in_a_row():
    args, step = pet_step([([det("dog", 0.8, 0.4)], [])] * 5)
    ctx = lambda t: node_kit.Context(t, None, 200.0)
    assert step(ctx(0.0)).end is None and step(ctx(0.1)).end is None
    third = step(ctx(0.2))
    assert third.end is not None and third.ok is True and third.throttle == 0.0 and third.state == "PET FOUND"


def test_a_flicker_does_not_stop_the_rover():
    frames = [([det("cat", 0.6, 0.4)], [])] * 2 + [([], [])] + [([det("cat", 0.6, 0.4)], [])] * 2
    args, step = pet_step(frames)
    results = [step(node_kit.Context(i * 0.1, None, 200.0)) for i in range(5)]
    assert all(r.end is None and r.throttle == 0.2 for r in results)


def test_stop_closeness_ignores_a_far_pet():
    args, step = pet_step([([det("dog", 0.9, 0.3)], [])] * 6, stop_closeness=0.75)
    assert all(step(node_kit.Context(i * 0.1, None, 200.0)).end is None for i in range(6))
    args, step = pet_step([([det("dog", 0.9, 0.8)], [])] * 6, stop_closeness=0.75)
    assert [step(node_kit.Context(i * 0.1, None, 200.0)).end is not None for i in range(3)] == [False, False, True]


def test_pet_run_end_to_end_with_stopping_distance():
    clock = FakeClock()
    args = pet_args(seconds=10.0)
    # The pet comes into view at 1.0 s; the sonar sees it ahead and it closes in until the rover stops.
    od = type("Od", (), {})()
    od.detect = lambda model, frame, conf, imgsz, classes, hfov: ([det("dog", 0.8, 0.5)] if clock.now >= 1.0 else [], [])
    link = FakeLink(clock, sonar=lambda t: max(60.0, 200.0 - 80.0 * t))
    log = quiet_log()
    step = node2_pet_stop.make_step(od, None, args, node2_pet_stop.Tally(), log)
    result = node_kit.drive(args, link, log, step, clock=clock, sleep=clock.sleep,
                            timeout=lambda c: ("Time ran out with no confirmed pet", False))
    assert result["ok"] is True and result["outcome"].startswith("Pet found")
    assert 1.1 <= result["seconds"] <= 1.6
    assert link.sent[-1] == (0.0, 0.0) and "rollout_cm" in result


def test_no_pet_in_time_is_a_fail():
    clock = FakeClock()
    args = pet_args(seconds=1.0)
    od = ScriptedOd([([], [])])
    log = quiet_log()
    result = node_kit.drive(args, FakeLink(clock), log, node2_pet_stop.make_step(od, None, args, node2_pet_stop.Tally(), log),
                            clock=clock, sleep=clock.sleep, timeout=lambda c: ("Time ran out with no confirmed pet", False))
    assert result["ok"] is False


# ------------------------------------------------------ node 3: obstacle avoid

def avoid_setup(frames_by_time, **over):
    clock = FakeClock()
    args = make_args(conf=0.35, imgsz=None, hfov=66.0, near_start=0.62, near_stop=0.85, slow_factor=0.75,
                     after_pass_s=2.0, seconds=over.pop("seconds", 20.0), **over)
    od = type("Od", (), {})()
    od.detect = lambda model, frame, conf, imgsz, classes, hfov: ([], frames_by_time(clock.now))
    params = AvoidanceParams(hfov_deg=66.0, cruise_throttle=0.2, slow_factor=0.75)
    progress = node3_avoid.Progress()
    log = quiet_log()
    step = node3_avoid.make_step(od, None, args, ObstacleAvoider(params, clock=clock), progress, log, {"chair"})
    return clock, args, progress, log, step


def chair(closeness, left=-20.0, right=-5.0):
    return [det("chair", 0.8, closeness, left, right)]


def test_swerves_then_reports_passed():
    # A chair on the left appears at 1 s, is close until 2 s, then the path is clear.
    clock, args, progress, log, step = avoid_setup(lambda t: chair(0.75) if 1.0 <= t < 2.0 else [])
    link = FakeLink(clock)
    result = node_kit.drive(args, link, log, step, clock=clock, sleep=clock.sleep,
                            timeout=lambda c: node3_avoid.timeout_result(progress))
    assert result["ok"] is True and result["outcome"] == "Obstacle passed"
    assert progress.avoided is True
    steering = [s for t, s in link.sent if t > 0]
    assert any(s > 0 for s in steering), "it should have steered right, away from a chair on the left"
    assert max(t for t, _ in link.sent) <= 0.2 and link.sent[-1] == (0.0, 0.0)
    swerve_throttles = {round(t, 3) for t, s in link.sent if t > 0 and s != 0}
    assert swerve_throttles == {0.15}, swerve_throttles  # slow while swerving


def test_obstacle_dead_ahead_and_close_stops_with_a_fail():
    clock, args, progress, log, step = avoid_setup(lambda t: chair(0.9, -10.0, 10.0) if t >= 1.0 else [])
    result = node_kit.drive(args, FakeLink(clock), log, step, clock=clock, sleep=clock.sleep,
                            timeout=lambda c: node3_avoid.timeout_result(progress))
    assert result["ok"] is False and result["outcome"].startswith("Stopped")


def test_no_obstacle_seen_is_a_fail_and_it_still_drove_straight():
    clock, args, progress, log, step = avoid_setup(lambda t: [], seconds=2.0)
    link = FakeLink(clock)
    result = node_kit.drive(args, link, log, step, clock=clock, sleep=clock.sleep,
                            timeout=lambda c: node3_avoid.timeout_result(progress))
    assert result["ok"] is False and "no obstacle was ever close enough" in result["outcome"]
    assert all(s == 0.0 for t, s in link.sent)


def test_camera_misses_it_and_the_sonar_backstop_catches_it():
    clock, args, progress, log, step = avoid_setup(lambda t: [])
    link = FakeLink(clock, sonar=lambda t: 200.0 if t < 1.0 else 48.0)
    result = node_kit.drive(args, link, log, step, clock=clock, sleep=clock.sleep,
                            timeout=lambda c: node3_avoid.timeout_result(progress))
    assert result["ok"] is False and "sonar backstop" in result["outcome"]


def test_far_obstacle_is_ignored_until_it_is_close():
    clock, args, progress, log, step = avoid_setup(lambda t: chair(0.4), seconds=1.0)
    link = FakeLink(clock)
    node_kit.drive(args, link, log, step, clock=clock, sleep=clock.sleep, timeout=lambda c: node3_avoid.timeout_result(progress))
    assert progress.avoided is False and progress.first_seen is not None
    assert all(s == 0.0 for t, s in link.sent)


def test_timeout_wording():
    p = node3_avoid.Progress()
    assert node3_avoid.timeout_result(p)[1] is False
    p.avoided = True
    assert node3_avoid.timeout_result(p) == ("Time ran out while still swerving", False)
    p.clear_since = 3.0
    assert node3_avoid.timeout_result(p)[1] is True
