"""Sonar and camera together: a far camera object must not stop the rover; a near one must."""
import threading
from pathlib import Path
from unittest.mock import patch
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import pytest
from auto_io import DemoIO
from rover_dashboard import Runtime
from paws_nav.obstacle_avoidance import AvoidanceParams, Obstacle, ObstacleAvoider
from paws_nav.ultrasonic import (FusionThresholds, THRESHOLDS, configure_thresholds, fuse_obstacles,
                                 pet_close_enough, range_closeness, sonar_range_cm)

AHEAD = dict(left_deg=-5, right_deg=5)  # a chair straight ahead
BESIDE = dict(left_deg=25, right_deg=31)  # outside the rover's path


def chair(closeness=.75, **where):
    return Obstacle(closeness=closeness, label='chair', **(where or AHEAD))


def sensors(sonar_cm=200, **extra):
    base = dict(connected=True, vision_ready=True, sonar_cm=sonar_cm, sonar_state='range', motor=(.12, 0),
                dog_confidence=0, cat_confidence=0, obstacles=[])
    base.update(extra)
    return base


@pytest.fixture
def runtime():
    with patch.object(threading.Thread, "start"):
        return Runtime(DemoIO())


def start(runtime, test):
    runtime.command(dict(action="test", owner="test-browser", test=test))
    runtime.previous_manual_throttle = .12


# ---- the building blocks -------------------------------------------------------------

def test_sonar_range_ignores_unusable_readings():
    assert sonar_range_cm(sensors(150)) == 150
    assert sonar_range_cm(sensors(None, sonar_state='no_echo')) is None
    assert sonar_range_cm(sensors(float('nan'))) is None
    assert sonar_range_cm(sensors(1)) is None
    assert sonar_range_cm(sensors(500)) is None
    assert sonar_range_cm(dict()) is None


def test_defaults_are_the_agreed_thresholds():
    assert (THRESHOLDS.react_cm, THRESHOLDS.pet_stop_cm, THRESHOLDS.stop_cm) == (120, 100, 60)


def test_far_object_in_path_is_ignored_when_sonar_reads_far():
    fusion = fuse_obstacles(sensors(300), [chair(.9)])
    assert fusion.obstacles == [] and fusion.ignored == 1 and fusion.range_cm == 300


def test_near_object_in_path_counts_whatever_the_camera_proxy_says():
    # a chair low in the frame (proxy .40) but the sonar says 100 cm: it matters
    fusion = fuse_obstacles(sensors(100), [chair(.40)])
    assert len(fusion.obstacles) == 1 and fusion.ignored == 0


def test_closeness_follows_the_sonar_range():
    params = AvoidanceParams()
    assert range_closeness(60, params) >= params.near_stop  # stop range
    assert range_closeness(50, params) >= params.near_stop
    assert params.near_start <= range_closeness(120, params) < params.near_stop  # just reacting
    assert range_closeness(90, params) < range_closeness(70, params)  # nearer is closer
    assert range_closeness(61, params) < params.near_stop  # still a swerve, not a stop


def test_side_objects_are_not_range_checked():
    fusion = fuse_obstacles(sensors(300), [chair(.8, **BESIDE), chair(.3, **BESIDE)])
    assert [o.closeness for o in fusion.obstacles] == [.8] and fusion.ignored == 0


@pytest.mark.parametrize('closeness,kept', [(.3, 0), (.61, 0), (.62, 1), (.9, 1)])
def test_no_echo_falls_back_to_the_camera_proxy(closeness, kept):
    fusion = fuse_obstacles(sensors(None, sonar_state='no_echo'), [chair(closeness)])
    assert len(fusion.obstacles) == kept and fusion.ignored == 1 - kept


def test_fused_closeness_drives_the_avoider():
    def command(distance):
        avoider = ObstacleAvoider(AvoidanceParams(), clock=lambda: 100.)
        return avoider.update(fuse_obstacles(sensors(distance), [chair(.30, left_deg=-12, right_deg=-2)]).obstacles)

    assert command(300).state == 'CLEAR'  # far: carry on
    assert command(110).state == 'AVOIDING' and command(110).steering_deg > 0  # near, on the left: steer right
    assert command(55).state == 'STOP'  # inside the stop range an obstacle ahead is a stop, not a swerve
    assert command(80).state == 'AVOIDING'


def test_pet_stop_range():
    assert pet_close_enough(sensors(95)) == '95 cm'
    assert pet_close_enough(sensors(150)) is None
    assert pet_close_enough(sensors(150, pet_closeness=.9)) is not None  # camera says it is right here
    assert pet_close_enough(sensors(None, sonar_state='no_echo', pet_closeness=.3)) is None
    assert pet_close_enough(sensors(None, sonar_state='no_echo', pet_closeness=.7)) is not None
    assert pet_close_enough(sensors(None, sonar_state='no_echo')) is not None  # unknown distance: stop


def test_threshold_configuration_is_validated_and_all_or_nothing():
    before = (THRESHOLDS.react_cm, THRESHOLDS.pet_stop_cm, THRESHOLDS.stop_cm)
    try:
        for bad in (dict(stop_cm=130), dict(stop_cm=40), dict(react_cm=500), dict(pet_stop_cm=20)):
            with pytest.raises(ValueError):
                configure_thresholds(**bad)
            assert (THRESHOLDS.react_cm, THRESHOLDS.pet_stop_cm, THRESHOLDS.stop_cm) == before
        configure_thresholds(react_cm=150, stop_cm=70)
        assert (THRESHOLDS.react_cm, THRESHOLDS.stop_cm) == (150, 70)
    finally:
        configure_thresholds(*before)
    assert FusionThresholds().react_cm == 120


# ---- the dashboard tests ---------------------------------------------------------------

def test_straight_ignores_a_far_chair_the_camera_sees(runtime):
    start(runtime, 'straight')
    out = runtime.test_step(sensors(None, sonar_state='no_echo', obstacles=[chair(.30)]))  # 25 m away
    assert out == (.12, 0) and runtime.mode == 'test'
    assert 'ignored' in runtime.test_result
    out = runtime.test_step(sensors(300, obstacles=[chair(.90)]))  # sonar says far
    assert out[0] > 0 and runtime.mode == 'test'


def test_straight_stops_for_a_near_chair(runtime):
    start(runtime, 'straight')
    assert runtime.test_step(sensors(100, obstacles=[chair(.40)])) == (0, 0)
    assert runtime.test_result.startswith('Stopped: camera obstacle in straight path (100 cm)')


def test_straight_still_stops_when_the_camera_says_close_but_sonar_has_no_echo(runtime):
    start(runtime, 'straight')
    assert runtime.test_step(sensors(None, sonar_state='no_echo', obstacles=[chair(.75)])) == (0, 0)
    assert runtime.test_result == 'Stopped: camera obstacle in straight path'


def test_straight_still_stops_for_anything_the_sonar_sees_close_without_the_camera(runtime):
    start(runtime, 'straight')
    assert runtime.test_step(sensors(45)) == (0, 0)
    assert 'at least 50 cm' in runtime.test_result


def test_avoid_ignores_far_and_swerves_for_near(runtime):
    start(runtime, 'avoid')
    far = runtime.test_step(sensors(300, obstacles=[chair(.9, left_deg=-12, right_deg=-2)]))
    assert far[0] > 0 and far[1] == 0 and runtime.mode == 'test'
    near = runtime.test_step(sensors(100, obstacles=[chair(.3, left_deg=-12, right_deg=-2)]))
    assert near[0] > 0 and near[1] > 0 and runtime.mode == 'test'  # steering right, away from the left chair


def test_avoid_stops_instead_of_swerving_inside_the_stop_range(runtime):
    start(runtime, 'avoid')
    assert runtime.test_step(sensors(58, obstacles=[chair(.3)])) == (0, 0)
    assert runtime.test_result.startswith('Stopped:') and 'too close' in runtime.test_result


def test_pet_test_keeps_driving_while_the_pet_is_far_and_stops_when_near(runtime):
    start(runtime, 'pet')
    far = sensors(250, dog_confidence=.9)
    assert runtime.test_step(far)[0] > 0 and runtime.mode == 'test'
    near = sensors(80, dog_confidence=.9)
    assert runtime.test_step(near) == (0, 0)
    assert runtime.test_result.startswith('Passed: pet detected (80 cm)')


def test_pet_test_ignores_a_far_pet_when_there_is_no_echo(runtime):
    start(runtime, 'pet')
    s = sensors(None, sonar_state='no_echo', dog_confidence=.9, pet_closeness=.35)
    assert runtime.test_step(s)[0] > 0 and runtime.mode == 'test'


def test_the_send_path_uses_the_fused_obstacles(runtime):
    start(runtime, 'straight')
    runtime.test_step(sensors(None, sonar_state='no_echo', obstacles=[chair(.30)]))
    assert runtime.test_fused == []  # a far chair no longer blocks the no-echo path
