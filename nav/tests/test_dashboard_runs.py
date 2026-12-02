"""Exercise the dashboard test modes using the same runtime as the HTTP handler."""
import threading
from unittest.mock import patch
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import pytest
from auto_io import DemoIO
from rover_dashboard import Runtime

@pytest.fixture
def runtime():
    with patch.object(threading.Thread, "start"):
        return Runtime(DemoIO())

def start(runtime, test):
    runtime.command(dict(action="test", owner="test-browser", test=test))

def test_stop_and_exclusive_control(runtime):
    start(runtime, "straight")
    with pytest.raises(ValueError):
        runtime.command(dict(action="manual", owner="test-browser", throttle=.1))
    runtime.command(dict(action="stop", owner="test-browser"))
    assert runtime.mode == "off" and runtime.io.command == (0, 0)

def test_preflight_and_pet(runtime):
    start(runtime, "preflight")
    from time import monotonic
    for phase, elapsed in enumerate((.2, 1., 1.8)):
        runtime.test_started = monotonic() - elapsed
        for _ in range(2):
            runtime.io.send(*runtime.test_step(runtime.io.snapshot()))
    runtime.test_started -= 3
    assert runtime.test_step(runtime.io.snapshot()) == (0, 0)
    assert runtime.test_result.startswith("Passed")
    start(runtime, "pet")
    sensors = runtime.io.snapshot()
    sensors["dog_confidence"] = .9
    assert runtime.test_step(sensors) == (0, 0)
    assert runtime.test_result.startswith("Passed")

def test_timeout_and_lost_heartbeat(runtime):
    start(runtime, "straight")
    assert runtime.test_step(runtime.io.snapshot()) == (.03, 0)
    runtime.test_started -= 6
    assert runtime.test_step(runtime.io.snapshot()) == (0, 0)
    start(runtime, "avoid")
    runtime.lease -= 2
    with patch("rover_dashboard.time.sleep", side_effect=lambda _: setattr(runtime, "running", False)):
        runtime.run()
    assert runtime.mode == "off" and runtime.io.command == (0, 0)
    assert "heartbeat" in runtime.test_result

@pytest.mark.parametrize("name,seconds", [("box", 14), ("circuit", 21), ("circuit-camera", 21)])
def test_course_finishes_and_stops(runtime, name, seconds):
    start(runtime, name)
    assert sum(item[0] for item in runtime.course) == seconds
    assert runtime.test_step(runtime.io.snapshot()) == (.03, 0)
    runtime.test_started -= seconds + .1
    assert runtime.test_step(runtime.io.snapshot()) == (0, 0)
    assert runtime.mode == "off" and "complete" in runtime.test_result

def test_pet_detection_pauses_course(runtime):
    start(runtime, "circuit-camera")
    runtime.io.inject = "dog"
    runtime.test_tick -= 1
    previous = runtime.test_started
    assert runtime.test_step(runtime.io.snapshot()) == (0, 0)
    assert runtime.test_started > previous + .9
    runtime.io.inject = "clear"
    assert runtime.test_step(runtime.io.snapshot()) == (.03, 0)

def test_sonar_and_reported_motor_stop(runtime):
    start(runtime, "box")
    sensors = runtime.io.snapshot()
    sensors["sonar_cm"] = 20
    assert runtime.test_step(sensors) == (0, 0) and runtime.mode == "off"
    start(runtime, "straight")
    sensors.update(sonar_cm=200, motor=(0, 0))
    runtime.previous_manual_throttle = .15
    for _ in range(5):
        runtime.test_step(sensors)
    assert runtime.mode == "off" and "zero throttle" in runtime.test_result

def test_shutdown_requires_idle_and_blocks_further_motion(runtime):
    from unittest.mock import Mock
    runtime.battery = Mock()
    runtime.sensors = dict(connected=True, motor=(.1, 0))
    request = dict(action="shutdown", owner="test-browser")
    with pytest.raises(ValueError):
        runtime.command(request)
    runtime.battery.request_shutdown.assert_not_called()
    runtime.sensors["motor"] = (0, 0)
    runtime.command(request)
    runtime.battery.request_shutdown.assert_called_once_with()
    assert runtime.shutdown_requested
    with pytest.raises(ValueError):
        start(runtime, "straight")

@pytest.mark.parametrize('animal', ['dog', 'cat'])
def test_search_stops_and_persists_confirming_photo(tmp_path, animal):
    from sightings import Sightings

    class PhotoIO(DemoIO):
        def snapshot(self):
            sensors = super().snapshot()
            sensors[animal + '_confidence'] = .95
            sensors['sighting_jpeg'] = f'frame {self.frame}'.encode()
            return sensors

    io = PhotoIO()
    db = tmp_path / 'sightings.sqlite3'
    with patch.object(threading.Thread, 'start'):
        runtime = Runtime(io, open_loop_auto=True, obstacle_avoidance=True, sightings=Sightings(db))
    runtime.sensors = io.snapshot()
    runtime.command(dict(action='start', owner='test-browser', radius=5))

    def finish(_):
        if io.frame >= 5:
            runtime.running = False

    with patch('rover_dashboard.time.sleep', side_effect=finish):
        runtime.run()
    assert runtime.mode == 'off' and io.command == (0, 0)
    assert 'sighting_jpeg' not in runtime.snapshot()['sensors']
    assert runtime.sighting_status == 'Sighting saved.'
    reopened = Sightings(db)
    sighting, = reopened.list()
    assert sighting['animal'] == animal and sighting['distance_m'] >= 0
    assert reopened.photo(sighting['id']) == b'frame 4'

def test_sighting_requires_three_fresh_clear_frames_to_rearm(runtime):
    runtime.sighting_latched = True
    runtime.sighting_last_frame = 1
    def observe(frame, confidence=0, ready=True):
        runtime.observe_sighting_clearance(dict(frame_id=frame, dog_confidence=confidence, vision_ready=ready))
    observe(2)
    observe(2)
    observe(3, ready=False)
    observe(4)
    observe(5, confidence=.5)
    observe(6)
    observe(7)
    assert runtime.sighting_latched
    observe(8)
    assert not runtime.sighting_latched

def test_fresh_no_echo_continues_timed_test_until_normal_end(runtime):
    start(runtime, "straight")
    sensors = runtime.io.snapshot()
    sensors.update(sonar_cm=None, sonar_state="no_echo", vision_ready=False)
    runtime.previous_manual_throttle = .15
    assert runtime.test_step(sensors) == (.12, 0)
    runtime.test_started -= 6
    assert runtime.test_step(sensors) == (0, 0)
    assert "straight run complete" in runtime.test_result


def test_box_requires_fresh_sonar_telemetry(runtime):
    start(runtime, "box")
    sensors = runtime.io.snapshot()
    sensors.update(sonar_cm=None, sonar_state="unavailable")
    assert runtime.test_step(sensors) == (0, 0)
    assert runtime.mode == "off"

def test_straight_continues_with_camera_obstacle_and_far_sonar(runtime):
    from paws_nav.obstacle_avoidance import Obstacle

    start(runtime, "straight")
    sensors = runtime.io.snapshot()
    sensors.update(sonar_cm=386.5, sonar_state="range", obstacles=[Obstacle(-4, 4, .75, "chair")])
    runtime.previous_manual_throttle = .12
    assert runtime.test_step(sensors) == (.12, 0)


@pytest.mark.parametrize('test_name', ['straight', 'box', 'pet', 'avoid', 'circuit', 'circuit-camera'])
def test_driving_diagnostics_stop_at_120_cm(runtime, test_name):
    start(runtime, test_name)
    sensors = runtime.io.snapshot()
    sensors.update(sonar_cm=120, sonar_state='range', obstacles=[])
    assert runtime.test_step(sensors) == (0, 0)
    assert 'within 120 cm' in runtime.test_result


def test_obstacle_course_rejoins_after_passing_and_finishes_at_five_metres(runtime):
    from paws_nav.obstacle_avoidance import Obstacle

    start(runtime, 'avoid')
    sensors = runtime.io.snapshot()
    sensors['obstacles'] = [Obstacle(-8, 8, .72, 'chair')]
    now = runtime.test_tick
    reason, steering, phase = runtime.obstacle_course_step(sensors, now)
    assert reason is None and steering != 0 and phase == 'Detouring'

    sensors['obstacles'] = []
    runtime.test_avoider._hold_until = 0
    runtime.detour_x = -.5
    runtime.detour_y = 1.
    assert runtime.obstacle_course_step(sensors, now) == (None, 0., 'Passing obstacle')
    runtime.detour_y = 2.
    reason, steering, phase = runtime.obstacle_course_step(sensors, now)
    assert reason is None and steering > 0 and phase == 'Rejoining original line'

    runtime.detour_x = -.1
    runtime.detour_y = 5.
    reason, steering, phase = runtime.obstacle_course_step(sensors, now)
    assert reason.startswith('Passed:') and steering == 0.


def test_obstacle_course_does_not_pass_if_still_off_line_at_finish(runtime):
    start(runtime, 'avoid')
    sensors = runtime.io.snapshot()
    runtime.detour_x = .5
    runtime.detour_y = 5.
    runtime.detour_rejoin_at = 3.
    reason, *_ = runtime.obstacle_course_step(sensors, runtime.test_tick)
    assert 'before rejoining' in reason
