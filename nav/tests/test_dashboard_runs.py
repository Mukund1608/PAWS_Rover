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

def test_sonar_and_reported_motor_stop(runtime):
    start(runtime, "straight")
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


def test_straight_requires_fresh_sonar_telemetry(runtime):
    start(runtime, "straight")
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


@pytest.mark.parametrize('test_name', ['straight', 'pet'])  # avoid: see below
def test_driving_diagnostics_stop_at_120_cm(runtime, test_name):
    start(runtime, test_name)
    sensors = runtime.io.snapshot()
    sensors.update(sonar_cm=120, sonar_state='range', obstacles=[])
    assert runtime.test_step(sensors) == (0, 0)
    assert 'within 120 cm' in runtime.test_result


# ---- the avoid test: sonar decides when to swerve, the camera confirms and picks the side ----

def avoid_sensors(runtime, sonar_cm=300., obstacles=(), **extra):
    from paws_nav.obstacle_avoidance import Obstacle
    sensors = runtime.io.snapshot()
    sensors.update(sonar_cm=sonar_cm, sonar_state='range' if sonar_cm is not None else 'no_echo',
                   obstacles=[Obstacle(*o) if not isinstance(o, Obstacle) else o for o in obstacles],
                   imu_ready=True, yaw_deg=100., motor=(.12, 0))
    sensors.update(extra)
    return sensors


def drive(runtime, sensors, cycles=1):
    out = None
    for _ in range(cycles):
        runtime.test_tick = runtime.test_tick - .1  # one 100 ms control cycle
        out = runtime.test_step(sensors)
    return out


def test_avoid_is_not_stopped_by_the_120_cm_rule(runtime):
    start(runtime, 'avoid')
    out = drive(runtime, avoid_sensors(runtime, sonar_cm=100.))  # nothing the camera sees: no swerve, no stop
    assert out[0] > 0 and runtime.mode == 'test'


def test_avoid_swerves_when_sonar_says_near_and_camera_confirms(runtime):
    start(runtime, 'avoid')
    sensors = avoid_sensors(runtime, sonar_cm=140., obstacles=[(-5, 5, .3, 'chair')])
    out = drive(runtime, sensors, cycles=3)
    assert out[0] > 0 and out[1] != 0 and runtime.mode == 'test'
    assert runtime.detour.phase == 'swerve'
    assert 'Swerving' in runtime.test_result


def test_avoid_ignores_a_far_chair_even_if_the_camera_thinks_it_is_close(runtime):
    start(runtime, 'avoid')
    sensors = avoid_sensors(runtime, sonar_cm=None, obstacles=[(-5, 5, .95, 'chair')])  # no echo at all
    out = drive(runtime, sensors, cycles=5)
    assert out == (.12, 0) or (out[0] > 0 and abs(out[1]) < 5)
    assert runtime.detour.detours == 0 and runtime.mode == 'test'


def test_avoid_stops_when_too_close_to_swerve(runtime):
    start(runtime, 'avoid')
    out = drive(runtime, avoid_sensors(runtime, sonar_cm=55., obstacles=[(-5, 5, .5, 'chair')]))
    assert out == (0, 0) and runtime.mode == 'off'
    assert 'too close to swerve' in runtime.test_result


def test_avoid_needs_a_fresh_gyro_and_camera(runtime):
    start(runtime, 'avoid')
    assert drive(runtime, avoid_sensors(runtime, imu_ready=False)) == (0, 0)
    assert 'gyro' in runtime.test_result
    start(runtime, 'avoid')
    assert drive(runtime, avoid_sensors(runtime, vision_ready=False)) == (0, 0)


def test_avoid_settings_come_from_the_command_line_values(runtime):
    runtime.avoid_params = dict(route_m=6., trigger_cm=120., stop_cm=70.)
    start(runtime, 'avoid')
    assert (runtime.detour.s.route_m, runtime.detour.s.trigger_cm, runtime.detour.s.stop_cm) == (6., 120., 70.)
    runtime.command(dict(action='stop', owner='test-browser'))
    runtime.avoid_params = dict(route_m=1.)
    with pytest.raises(ValueError):
        start(runtime, 'avoid')


# ---- run logs ------------------------------------------------------------------------------

class RoverIO(DemoIO):
    demo = False  # behaves like the real rover for logging purposes


def test_demo_runs_are_not_logged_but_rover_runs_are(tmp_path):
    import json
    with patch.object(threading.Thread, 'start'):
        sim = Runtime(DemoIO())
        real = Runtime(RoverIO())
    sim.test_log_dir = real.test_log_dir = tmp_path
    start(sim, 'straight')
    assert sim.run_log is None
    start(real, 'avoid')
    sensors = avoid_sensors(real, sonar_cm=140., obstacles=[(-5, 5, .3, 'chair')])
    drive(real, sensors, cycles=4)
    drive(real, avoid_sensors(real, sonar_cm=45., obstacles=[(-5, 5, .3, 'chair')]))  # inside the 50 cm backstop: ends the run
    records = list(tmp_path.glob('*_avoid.json'))
    assert len(records) == 1
    record = json.loads(records[0].read_text())
    assert record['result'].startswith('Stopped:') and len(record['samples']) >= 5
    assert record['settings']['trigger_cm'] == 150 and record['extra']['max_offset_m'] >= 0
    assert any('swerv' in text for _, text in record['events'])
    assert record['samples'][0]['sonar_cm'] == 140. and 'phase' in record['samples'][0]
    summary = (tmp_path / 'SUMMARY.md').read_text()
    assert summary.count('| avoid |') == 1 and summary.startswith('| Run |')


def test_operator_stop_also_saves_the_log(tmp_path):
    with patch.object(threading.Thread, 'start'):
        real = Runtime(RoverIO())
    real.test_log_dir = tmp_path
    start(real, 'avoid')
    drive(real, avoid_sensors(real))
    real.command(dict(action='stop', owner='test-browser'))
    assert len(list(tmp_path.glob('*_avoid.json'))) == 1
    real.command(dict(action='stop', owner='test-browser'))  # a second stop does not write a second record
    assert len(list(tmp_path.glob('*_avoid.json'))) == 1


def test_a_log_that_cannot_be_written_does_not_stop_the_test(tmp_path):
    from run_logger import RunLogger
    blocker = tmp_path / 'file'
    blocker.write_text('x')
    log = RunLogger(blocker / 'sub', 'avoid')
    log.sample(0., sonar_cm=100.)
    assert log.finish('Stopped: test') is None


@pytest.mark.parametrize("rejoined, neutral", [(True, True), (True, False), (False, True)])
def test_full_search_demo_saves_and_stops_without_running_pump(runtime, tmp_path, rejoined, neutral):
    from sightings import Sightings

    runtime.sightings = Sightings(tmp_path / "sightings.db")
    base_snapshot = runtime.io.snapshot
    pump_commands = []

    def snapshot():
        return dict(base_snapshot(), sonar_cm=300, motor=(0, 0) if neutral else (.12, 0),
                    pump_reported=0, sighting_jpeg=b"test photo")

    runtime.io.snapshot = snapshot
    runtime.io.pump = pump_commands.append
    runtime.sensors = snapshot()
    runtime.command(dict(action="start", owner="test-browser", demo_route=True))
    assert runtime.auto.plan["points"] == [[0., 7.]]
    runtime.auto.rejoined = rejoined
    runtime.io.inject = "dog"

    # Drive real detection and control-loop ticks with a deterministic clock.
    now = runtime.lease
    runtime.auto.clock = lambda: now

    def tick(delay):
        nonlocal now
        now += delay
        runtime.lease = now
        if runtime.mode == "off":
            runtime.running = False

    with patch("rover_dashboard.time.monotonic", side_effect=lambda: now), patch(
            "rover_dashboard.time.sleep", side_effect=tick):
        runtime.run()

    rows = runtime.sightings.list()
    assert len(rows) == 1 and runtime.sightings.photo(rows[0]["id"]) == b"test photo"
    assert rows[0]["plan"]["points"] == [[0., 7.]]
    assert runtime.mode == "off" and runtime.io.command == (0, 0)
    assert True not in pump_commands


def test_demo_pet_approach_stops_at_image_cue_and_keeps_capture(runtime):
    auto = runtime.auto
    sensors = dict(runtime.io.snapshot(), connected=True, imu_ready=True,
                   vision_ready=True, yaw_deg=0., sonar_cm=300., dog_confidence=.9,
                   pet_geometry={'dog': (.5, .65)}, sighting_jpeg=b'first')
    now = 10.
    auto.clock = lambda: now
    auto.start(5, sensors, demo_route=True)
    auto.rejoined = True
    for frame in range(1, 4):
        now += .1
        sensors['frame_id'] = frame
        auto.step(sensors)
    assert auto.active and auto.reason == 'Approaching confirmed pet'
    now += .1
    sensors.update(frame_id=4, pet_geometry={'dog': (.5, .79)}, sighting_jpeg=b'close')
    assert auto.step(sensors) == (0., 0.)
    assert auto.sighting == ('dog', .9) and auto.pet_capture[1] == b'close'
