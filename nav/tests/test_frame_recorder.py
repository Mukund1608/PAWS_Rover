"""Camera frames saved with a test run (see scripts/frame_recorder.py)."""
import json
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from auto_io import DemoIO
from frame_recorder import FrameRecorder, describe
from rover_dashboard import Runtime

JPEG = b"\xff\xd8fake jpeg bytes\xff\xd9"


def lines(folder):
    return [json.loads(line) for line in (Path(folder) / "frames.jsonl").read_text().splitlines()]


def test_frames_are_saved_with_time_and_detections(tmp_path):
    started = time.monotonic()
    recorder = FrameRecorder(tmp_path / "run_frames", started)
    detections = [dict(kind="pet", label="dog", conf=.81, box=[1, 2, 3, 4])]
    assert recorder.offer(7, JPEG, started + 1.25, detections, "AI HAT+")
    assert recorder.offer(8, JPEG + b"x", started + 1.35)
    summary = recorder.close()
    assert summary["recorded"] == 2 and summary["dropped"] == 0 and summary["stopped"] is None
    assert (tmp_path / "run_frames" / "000007.jpg").read_bytes() == JPEG
    rows = lines(tmp_path / "run_frames")
    assert [r["frame_id"] for r in rows] == [7, 8] and rows[0]["t"] == 1.25
    assert rows[0]["detections"][0]["label"] == "dog" and rows[0]["backend"] == "AI HAT+"


def test_the_same_frame_is_not_saved_twice_and_every_n_thins_them(tmp_path):
    recorder = FrameRecorder(tmp_path / "a", time.monotonic(), every=3)
    for frame in (1, 1, 2, 3, 4, 5, 6, 7):
        recorder.offer(frame, JPEG, time.monotonic())
    summary = recorder.close()
    assert [r["frame_id"] for r in lines(tmp_path / "a")] == [1, 4, 7] and summary["recorded"] == 3


def test_a_slow_disk_drops_frames_instead_of_blocking(tmp_path):
    recorder = FrameRecorder(tmp_path / "slow", time.monotonic(), queue_size=2)
    gate = threading.Event()
    original = recorder._write
    recorder._write = lambda *args: (gate.wait(5), original(*args))
    start = time.monotonic()
    for frame in range(1, 40):
        recorder.offer(frame, JPEG, time.monotonic())
    assert time.monotonic() - start < 1  # offer() never waited for the writer
    gate.set()
    summary = recorder.close()
    assert summary["dropped"] > 0 and summary["recorded"] + summary["dropped"] <= 39


def test_recording_stops_by_itself_when_the_disk_is_nearly_full(tmp_path):
    recorder = FrameRecorder(tmp_path / "full", time.monotonic())
    with patch("frame_recorder.shutil.disk_usage", return_value=SimpleNamespace(free=100)):
        recorder.offer(1, JPEG, time.monotonic())
        summary = recorder.close()
    assert summary["recorded"] == 0 and summary["stopped"] == "disk nearly full"


def test_frame_limit(tmp_path):
    recorder = FrameRecorder(tmp_path / "cap", time.monotonic(), max_frames=2)
    for frame in range(1, 6):
        recorder.offer(frame, JPEG, time.monotonic())
        time.sleep(.01)
    summary = recorder.close()
    assert summary["recorded"] == 2 and "limit" in summary["stopped"]


def test_an_unwritable_folder_never_raises(tmp_path):
    blocker = tmp_path / "file"
    blocker.write_text("x")
    recorder = FrameRecorder(blocker / "sub", time.monotonic())
    assert recorder.offer(1, JPEG, time.monotonic()) is False
    assert recorder.close()["stopped"].startswith("could not create")
    recorder.offer(2, None, 0)  # nonsense input is ignored too


def test_describe_turns_detections_into_json():
    from paws_nav.obstacle_avoidance import Obstacle
    pets = [dict(label="dog", conf=.8123, box=(1.04, 2, 3, 4), obstacle=Obstacle(-5, 5, .5, "dog"))]
    obstacles = [dict(label="chair", conf=.5, box=(10, 20, 30, 40), obstacle=Obstacle(1, 9, .4, "chair"))]
    rows = describe(pets, obstacles)
    json.dumps(rows)
    assert [r["kind"] for r in rows] == ["pet", "obstacle"] and rows[0]["conf"] == .812 and rows[1]["left_deg"] == 1


# ---- wired into the dashboard test runs ----------------------------------------------------

class RoverIO(DemoIO):
    demo = False  # behaves like the real rover for logging purposes
    recorder = None


def rover(tmp_path, every=1):
    with patch.object(threading.Thread, "start"):
        runtime = Runtime(RoverIO())
    runtime.test_log_dir = tmp_path
    runtime.record_frames_every = every
    return runtime


def start(runtime, test):
    runtime.command(dict(action="test", owner="test-browser", test=test))


def test_a_logged_run_records_frames_and_the_log_points_at_them(tmp_path):
    runtime = rover(tmp_path)
    start(runtime, "avoid-pet")
    recorder = runtime.io.recorder
    assert recorder is not None
    for frame in (1, 2, 3):
        recorder.offer(frame, JPEG, time.monotonic(), [])
    runtime.test_step(dict(runtime.io.snapshot(), frame_id=3, sonar_cm=300., sonar_state="range", imu_ready=True,
                           yaw_deg=100., motor=(.12, 0), obstacles=[], vision_ready=True, gyro_dps=[0, 0, 1.5]))
    runtime.command(dict(action="stop", owner="test-browser"))
    assert runtime.io.recorder is None and runtime.frame_recorder is None
    record = json.loads(next(tmp_path.glob("*_avoid-pet.json")).read_text())
    frames = record["extra"]["frames"]
    assert frames["recorded"] == 3 and frames["folder"] == next(tmp_path.glob("*_frames")).name
    assert record["samples"][-1]["frame_id"] == 3 and record["samples"][-1]["gyro_dps"] == [0, 0, 1.5]
    assert len(list(next(tmp_path.glob("*_frames")).glob("*.jpg"))) == 3


def test_frame_recording_can_be_turned_off(tmp_path):
    runtime = rover(tmp_path, every=0)
    start(runtime, "avoid")
    assert runtime.io.recorder is None and runtime.frame_recorder is None
    runtime.command(dict(action="stop", owner="test-browser"))
    assert not list(tmp_path.glob("*_frames"))
    assert len(list(tmp_path.glob("*_avoid.json"))) == 1


def test_demo_runs_record_nothing(tmp_path):
    with patch.object(threading.Thread, "start"):
        runtime = Runtime(DemoIO())
    runtime.test_log_dir = tmp_path
    start(runtime, "avoid")
    assert runtime.frame_recorder is None
    runtime.command(dict(action="stop", owner="test-browser"))
    assert list(tmp_path.iterdir()) == []
