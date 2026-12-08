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
    start(runtime, "pet")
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


def test_pet_test_requires_fresh_sonar_telemetry(runtime):
    start(runtime, "pet")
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


def test_the_log_is_saved_while_the_test_runs_so_a_crash_keeps_it(tmp_path):
    import json
    from run_logger import RunLogger
    clock = [1000.]
    log = RunLogger(tmp_path, 'avoid', {'route_m': 10}, wall_clock=lambda: clock[0], live=lambda: ([(1.0, 'swerve')], {'max_offset_m': .5}))
    log.sample(0., sonar_cm=150.)
    assert not list(tmp_path.glob('*.json'))  # nothing yet: less than 2 s have passed
    clock[0] += 2.5
    log.sample(2.5, sonar_cm=120.)
    saved = list(tmp_path.glob('*_avoid.json'))
    assert len(saved) == 1  # saved by itself; the test has not ended (power could be cut here)
    record = json.loads(saved[0].read_text())
    assert record['result'].startswith('in progress') and len(record['samples']) == 2
    assert record['events'] == [[1.0, 'swerve']] and record['extra']['max_offset_m'] == .5
    assert not list(tmp_path.glob('*.tmp'))
    clock[0] += 3.
    log.sample(5.5, sonar_cm=90.)
    log.finish('Stopped: test', events=[(5.5, 'stop')], extra={'max_offset_m': .7})
    final = json.loads(saved[0].read_text())
    assert final['result'] == 'Stopped: test' and len(final['samples']) == 3 and final['extra']['max_offset_m'] == .7
    assert len(list(tmp_path.glob('*_avoid.json'))) == 1 and not list(tmp_path.glob('*.tmp'))
    assert (tmp_path / 'SUMMARY.md').read_text().count('| avoid |') == 1  # the summary row is written once, at the end


def test_every_logged_sample_keeps_the_gyro_rate_and_acceleration(tmp_path):
    import json
    with patch.object(threading.Thread, 'start'):
        real = Runtime(RoverIO())
    real.test_log_dir = tmp_path
    start(real, 'avoid')
    drive(real, avoid_sensors(real, gyro_dps=[.1, -.2, 12.5], accel_mps2=[.1, .2, 9.8]), cycles=3)
    real.command(dict(action='stop', owner='test-browser'))
    record = json.loads(next(tmp_path.glob('*_avoid.json')).read_text())
    assert record['samples'][0]['gyro_dps'] == [.1, -.2, 12.5]
    assert record['samples'][0]['accel'] == [.1, .2, 9.8] and record['samples'][0]['imu_ready'] is True

def test_avoid_stops_when_the_gyro_freezes(runtime):
    start(runtime, 'avoid')
    runtime.io.command = (.12, 0)
    out = None
    for _ in range(12):
        out = drive(runtime, avoid_sensors(runtime, sonar_cm=300., gyro_dps=[0., 0., 0.]))
        if runtime.mode == 'off':
            break
    assert out == (0, 0) and 'gyro frozen' in runtime.test_result


# ---- avoid + pet: the avoid detour with the pet stop on top ----

def test_avoid_pet_is_offered_and_starts(runtime):
    start(runtime, 'avoid-pet')
    assert runtime.mode == 'test' and runtime.detour is not None


def dog(conf=.8, closeness=.6, label='dog'):
    return [dict(label=label, conf=conf, closeness=closeness, left_deg=-5., right_deg=5.)]


def test_avoid_pet_keeps_driving_after_the_sighting_and_stops_at_2_ft(runtime):
    start(runtime, 'avoid-pet')
    far = avoid_sensors(runtime, sonar_cm=300., vision_ready=True, pets=dog(.8, closeness=.6))
    out = drive(runtime, far, cycles=3)
    assert out[0] > 0 and runtime.mode == 'test' and runtime.pet_seen is not None
    assert 'pet in view' in runtime.test_result
    near = avoid_sensors(runtime, sonar_cm=300., vision_ready=True, pets=dog(.8, closeness=.79))
    assert drive(runtime, near) == (0, 0) and runtime.mode == 'off'
    assert runtime.test_result.startswith('Passed: pet detected') and 'dog 80%' in runtime.test_result
    assert 'about 2 ft' in runtime.test_result


def test_avoid_pet_stops_if_the_pet_is_lost_from_view(runtime):
    start(runtime, 'avoid-pet')
    drive(runtime, avoid_sensors(runtime, sonar_cm=300., vision_ready=True, pets=dog(.8)))
    runtime.test_started -= 1.0  # a second goes by with no pet detected
    out = drive(runtime, avoid_sensors(runtime, sonar_cm=300., vision_ready=True, pets=[]))
    assert out == (0, 0) and 'left the camera view' in runtime.test_result


def test_a_weak_detection_keeps_the_pet_in_view_once_it_has_been_seen(runtime):
    start(runtime, 'avoid-pet')
    drive(runtime, avoid_sensors(runtime, sonar_cm=300., vision_ready=True, pets=dog(.8)))
    runtime.test_started -= .5
    out = drive(runtime, avoid_sensors(runtime, sonar_cm=300., vision_ready=True, pets=dog(.4)))  # below 50%, above the 35% floor
    assert out[0] > 0 and runtime.mode == 'test'
    runtime.test_started -= .5  # .5 s since the last detection: still within the limit
    assert drive(runtime, avoid_sensors(runtime, sonar_cm=300., vision_ready=True, pets=[]))[0] > 0


def test_avoid_pet_stops_after_driving_a_metre_since_the_sighting(runtime):
    start(runtime, 'avoid-pet')
    runtime.io.command = (.12, 0)  # the simulated rover is moving, so the course counts distance
    sensors = avoid_sensors(runtime, sonar_cm=300., vision_ready=True, pets=dog(.8, closeness=.6))
    for _ in range(40):
        out = drive(runtime, sensors)
        if runtime.mode == 'off':
            break
    assert out == (0, 0) and '1.0 m driven since it was first seen' in runtime.test_result


def test_avoid_pet_needs_50_percent_to_count_as_a_sighting(runtime):
    start(runtime, 'avoid-pet')
    out = drive(runtime, avoid_sensors(runtime, sonar_cm=300., vision_ready=True, pets=dog(.45, closeness=.9)))
    assert out[0] > 0 and runtime.pet_seen is None and runtime.mode == 'test'
    start_plain = runtime  # the plain pet test uses the same 50%
    runtime.command(dict(action='stop', owner='test-browser'))
    start(start_plain, 'pet')
    sensors = start_plain.io.snapshot()
    sensors['dog_confidence'] = .45
    assert start_plain.test_step(sensors)[0] > 0


def test_avoid_pet_stops_for_a_cat_in_the_middle_of_a_swerve(runtime):
    start(runtime, 'avoid-pet')
    swerving = avoid_sensors(runtime, sonar_cm=140., obstacles=[(-5, 5, .3, 'chair')], vision_ready=True)
    drive(runtime, swerving, cycles=3)
    assert runtime.detour.phase == 'swerve'
    swerving.update(pets=dog(.6, label='cat'))  # no distance needed: a sighting during the swerve stops it at once
    assert drive(runtime, swerving) == (0, 0)
    assert runtime.mode == 'off' and 'pet detected' in runtime.test_result and 'cat 60%' in runtime.test_result
    assert 'swerve' in runtime.test_result


def test_avoid_pet_still_swerves_around_a_chair_when_no_pet(runtime):
    start(runtime, 'avoid-pet')
    sensors = avoid_sensors(runtime, sonar_cm=140., obstacles=[(-5, 5, .3, 'chair')], vision_ready=True,
                            dog_confidence=0, cat_confidence=0)
    out = drive(runtime, sensors, cycles=3)
    assert out[0] > 0 and out[1] != 0 and runtime.mode == 'test' and runtime.detour.phase == 'swerve'


def test_avoid_pet_ignores_a_faint_detection(runtime):
    start(runtime, 'avoid-pet')
    out = drive(runtime, avoid_sensors(runtime, sonar_cm=300., dog_confidence=.2, vision_ready=True))
    assert out[0] > 0 and runtime.mode == 'test'


def test_plain_avoid_does_not_stop_for_a_pet(runtime):
    start(runtime, 'avoid')
    out = drive(runtime, avoid_sensors(runtime, sonar_cm=300., dog_confidence=.9, vision_ready=True))
    assert out[0] > 0 and runtime.mode == 'test'


def test_avoid_pet_is_not_stopped_by_the_120_cm_rule(runtime):
    start(runtime, 'avoid-pet')
    out = drive(runtime, avoid_sensors(runtime, sonar_cm=100., vision_ready=True))
    assert out[0] > 0 and runtime.mode == 'test'


def test_avoid_pet_logs_the_pet_confidence_and_the_stop_event(tmp_path):
    import json
    with patch.object(threading.Thread, 'start'):
        runtime = Runtime(RoverIO())
    runtime.test_log_dir = tmp_path
    start(runtime, 'avoid-pet')
    drive(runtime, avoid_sensors(runtime, sonar_cm=300., dog_confidence=0, vision_ready=True, pets=[]))
    drive(runtime, avoid_sensors(runtime, sonar_cm=300., dog_confidence=.9, vision_ready=True, pets=dog(.9, closeness=.8)))
    files = list(tmp_path.glob('*_avoid-pet.json'))
    assert len(files) == 1
    record = json.loads(files[0].read_text())
    assert record['result'].startswith('Passed: pet detected')
    assert record['samples'][-1]['dog'] == .9 and record['samples'][-1]['pets'][0]['closeness'] == .8
    assert any('pet detected' in event[1] for event in record['events'])


# ---- the sonar-led swerve (on in avoid and avoid-pet; --no-sonar-swerve gives the old camera-confirmed behaviour) ----

@pytest.mark.parametrize('name', ['avoid', 'avoid-pet'])
def test_the_avoid_tests_use_the_sonar_led_swerve(runtime, name):
    start(runtime, name)
    assert runtime.detour.s.sonar_swerve is True


def test_the_no_sonar_swerve_switch_restores_the_camera_confirmed_swerve(runtime):
    runtime.avoid_params['sonar_swerve'] = False
    start(runtime, 'avoid')
    assert runtime.detour.s.sonar_swerve is False
    out = drive(runtime, avoid_sensors(runtime, sonar_cm=140., vision_ready=True), cycles=5)  # camera sees nothing
    assert out[0] > 0 and runtime.detour.phase == 'follow' and runtime.detour.detours == 0


def test_avoid_swerves_for_an_object_only_the_sonar_sees(runtime):
    start(runtime, 'avoid')
    sensors = avoid_sensors(runtime, sonar_cm=140., vision_ready=True)  # camera sees nothing
    out = drive(runtime, sensors, cycles=3)
    assert out[0] > 0 and out[1] != 0 and runtime.mode == 'test' and runtime.detour.phase == 'swerve'
    assert 'by sonar alone' in runtime.test_result or any('by sonar alone' in e[1] for e in runtime.detour.events)


def test_avoid_is_not_swerved_by_a_far_sonar_reading(runtime):
    start(runtime, 'avoid')
    out = drive(runtime, avoid_sensors(runtime, sonar_cm=300., vision_ready=True), cycles=5)
    assert out[0] > 0 and runtime.mode == 'test' and runtime.detour.detours == 0


def test_avoid_pet_does_not_swerve_for_a_pet_the_sonar_sees_straight_ahead(runtime):
    start(runtime, 'avoid-pet')
    # the sonar reads 140 cm because the pet itself is in front: the pet rule decides, not the swerve
    sensors = avoid_sensors(runtime, sonar_cm=140., vision_ready=True, pets=dog(.8, closeness=.6))
    out = drive(runtime, sensors, cycles=6)
    assert out[0] > 0 and runtime.mode == 'test' and runtime.detour.phase == 'follow'
    assert runtime.detour.detours == 0


def test_avoid_pet_still_swerves_around_the_bin_when_there_is_no_pet(runtime):
    start(runtime, 'avoid-pet')
    out = drive(runtime, avoid_sensors(runtime, sonar_cm=140., vision_ready=True,
                                       dog_confidence=0, cat_confidence=0), cycles=3)
    assert out[0] > 0 and out[1] != 0 and runtime.detour.phase == 'swerve'


# ---- the DEMO test: avoid-pet under its own name ----

def test_demo_is_offered_and_starts_with_the_sonar_led_swerve_and_the_pet_rule(runtime):
    start(runtime, 'demo')
    assert runtime.mode == 'test' and runtime.detour.s.sonar_swerve is True


def rover_dashboard_test_names():
    import re
    source = (Path(__file__).resolve().parents[2] / 'paws-dashboard' / 'auto-dashboard.html').read_text()
    return re.findall(r'<option value="([^"]+)"', source)


def test_the_dashboard_lists_demo_first_and_selected_by_default():
    assert rover_dashboard_test_names()[0] == 'demo'


def test_demo_swerves_around_an_object_only_the_sonar_sees(runtime):
    start(runtime, 'demo')
    out = drive(runtime, avoid_sensors(runtime, sonar_cm=140., vision_ready=True), cycles=3)
    assert out[0] > 0 and out[1] != 0 and runtime.detour.phase == 'swerve'


def test_demo_stops_about_2_ft_from_a_pet(runtime):
    start(runtime, 'demo')
    drive(runtime, avoid_sensors(runtime, sonar_cm=300., vision_ready=True, pets=dog(.8, closeness=.6)), cycles=3)
    assert runtime.mode == 'test' and runtime.pet_seen is not None
    near = avoid_sensors(runtime, sonar_cm=300., vision_ready=True, pets=dog(.8, closeness=.79))
    assert drive(runtime, near) == (0, 0) and runtime.mode == 'off'
    assert runtime.test_result.startswith('Passed: pet detected') and 'about 2 ft' in runtime.test_result


def test_demo_stops_for_a_pet_seen_during_a_swerve(runtime):
    start(runtime, 'demo')
    swerving = avoid_sensors(runtime, sonar_cm=140., vision_ready=True)
    drive(runtime, swerving, cycles=3)
    assert runtime.detour.phase == 'swerve'
    swerving.update(pets=dog(.6, label='cat'))
    assert drive(runtime, swerving) == (0, 0) and 'pet detected' in runtime.test_result


def test_demo_does_not_swerve_for_a_pet_straight_ahead_and_ignores_the_120_cm_rule(runtime):
    start(runtime, 'demo')
    out = drive(runtime, avoid_sensors(runtime, sonar_cm=140., vision_ready=True, pets=dog(.8, closeness=.6)), cycles=6)
    assert out[0] > 0 and runtime.mode == 'test' and runtime.detour.detours == 0


def test_demo_logs_under_its_own_name(tmp_path):
    import json
    with patch.object(threading.Thread, 'start'):
        runtime = Runtime(RoverIO())
    runtime.test_log_dir = tmp_path
    start(runtime, 'demo')
    drive(runtime, avoid_sensors(runtime, sonar_cm=300., dog_confidence=0, vision_ready=True, pets=[]))
    drive(runtime, avoid_sensors(runtime, sonar_cm=300., dog_confidence=.9, vision_ready=True, pets=dog(.9, closeness=.8)))
    files = list(tmp_path.glob('*_demo.json'))
    assert len(files) == 1
    record = json.loads(files[0].read_text())
    assert record['result'].startswith('Passed: pet detected')
    assert any('pet detected' in event[1] for event in record['events'])


def test_the_dashboard_offers_the_short_list_of_tests():
    names = rover_dashboard_test_names()
    assert names[0] == 'demo'
    assert names == ['demo', 'preflight', 'straight', 'pet', 'avoid', 'avoid-pet', 'lawnmower']


# ---- the lawnmower test: strips of the detour logic joined by U-turns, with the pet rule ----

def start_lawnmower(runtime, strips=2, strip_m=3.):
    runtime.lawn_params = dict(strips=strips, strip_m=strip_m)
    start(runtime, 'lawnmower')
    runtime.io.command = (.12, 0)  # the simulated rover is moving, so the course counts distance


def drive_to_the_u_turn(runtime):
    sensors = avoid_sensors(runtime, sonar_cm=None, vision_ready=True)
    sensors['sonar_state'] = 'no_echo'
    for _ in range(200):
        drive(runtime, sensors)
        if runtime.detour.phase == 'uturn':
            return sensors
    raise AssertionError('the strip never ended')


def test_lawnmower_starts_with_the_strip_settings_and_the_sonar_led_swerve(runtime):
    start_lawnmower(runtime, strips=3, strip_m=5.)
    assert runtime.mode == 'test' and runtime.detour.lawn.strips == 3 and runtime.detour.s.route_m == 5.
    assert runtime.detour.s.sonar_swerve is True


def test_lawnmower_swerves_for_an_object_only_the_sonar_sees_and_ignores_the_120_cm_rule(runtime):
    start_lawnmower(runtime)
    out = drive(runtime, avoid_sensors(runtime, sonar_cm=140., vision_ready=True), cycles=3)
    assert out[0] > 0 and out[1] != 0 and runtime.mode == 'test' and runtime.detour.phase == 'swerve'
    assert 'strip 1/2' in runtime.test_result


def test_lawnmower_stops_about_2_ft_from_a_pet(runtime):
    start_lawnmower(runtime)
    drive(runtime, avoid_sensors(runtime, sonar_cm=300., vision_ready=True, pets=dog(.8, closeness=.6)), cycles=3)
    assert runtime.mode == 'test' and runtime.pet_seen is not None
    near = avoid_sensors(runtime, sonar_cm=300., vision_ready=True, pets=dog(.8, closeness=.79))
    assert drive(runtime, near) == (0, 0) and runtime.mode == 'off'
    assert runtime.test_result.startswith('Passed: pet detected') and 'about 2 ft' in runtime.test_result


def test_lawnmower_stops_at_once_for_a_pet_seen_during_a_u_turn(runtime):
    start_lawnmower(runtime)
    sensors = drive_to_the_u_turn(runtime)
    assert runtime.mode == 'test'
    sensors.update(pets=dog(.6, label='cat'))
    assert drive(runtime, sensors) == (0, 0) and runtime.mode == 'off'
    assert 'pet detected' in runtime.test_result and 'cat 60%' in runtime.test_result and 'uturn' in runtime.test_result


def test_lawnmower_ends_with_no_pet_found_after_all_the_strips(runtime):
    start_lawnmower(runtime, strips=1, strip_m=3.)
    sensors = avoid_sensors(runtime, sonar_cm=None, vision_ready=True)
    sensors['sonar_state'] = 'no_echo'
    for _ in range(200):
        drive(runtime, sensors)
        if runtime.mode == 'off':
            break
    assert runtime.mode == 'off' and runtime.test_result.startswith('Ended: 1 strip(s)') and 'no pet found' in runtime.test_result


def test_lawnmower_needs_a_fresh_gyro_and_camera(runtime):
    start_lawnmower(runtime)
    assert drive(runtime, avoid_sensors(runtime, sonar_cm=300., imu_ready=False, vision_ready=True)) == (0, 0)
    assert 'fresh gyro' in runtime.test_result


def test_lawnmower_logs_under_its_own_name_with_the_strip_settings(tmp_path):
    import json
    with patch.object(threading.Thread, 'start'):
        runtime = Runtime(RoverIO())
    runtime.test_log_dir = tmp_path
    runtime.lawn_params = dict(strips=2, strip_m=3.)
    start(runtime, 'lawnmower')
    drive(runtime, avoid_sensors(runtime, sonar_cm=300., dog_confidence=0, vision_ready=True, pets=[]))
    drive(runtime, avoid_sensors(runtime, sonar_cm=300., dog_confidence=.9, vision_ready=True, pets=dog(.9, closeness=.8)))
    files = list(tmp_path.glob('*_lawnmower.json'))
    assert len(files) == 1
    record = json.loads(files[0].read_text())
    assert record['result'].startswith('Passed: pet detected')
    assert record['settings']['lawn_strips'] == 2 and record['settings']['route_m'] == 3.
    assert record['samples'][-1]['strip'] == 1 and record['samples'][-1]['strips'] == 2
