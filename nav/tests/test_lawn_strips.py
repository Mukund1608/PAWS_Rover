"""The lawnmower circuit: strips driven by the detour logic, joined by gyro-closed U-turns (paws_nav/lawn_strips.py)."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import pytest
from paws_nav.detour import DetourSettings
from paws_nav.lawn_strips import LawnmowerCourse, LawnmowerSettings, UTURN

DT = .1
SPEED = .54
WHEELBASE = .3
START_YAW = 100.  # the gyro heading is a compass-like angle; the course must not care where it starts


def settings(**lawn):
    return DetourSettings(speed_mps=SPEED), LawnmowerSettings(**lawn)


class Sim:
    """A bicycle-model rover on an open floor. Positive steering turns right (the heading grows). Objects are
    (distance ahead of the start along the first strip, sideways offset) circles seen only by the sonar."""

    def __init__(self, course, objects=(), radius=.25, start_yaw=START_YAW):
        self.course = course
        self.yaw = self.start_yaw = start_yaw
        self.x = self.y = 0.
        self.t = 0.
        a = math.radians(start_yaw)
        self.objects = [(ahead * math.sin(a) + side * math.cos(a), ahead * math.cos(a) - side * math.sin(a))
                        for ahead, side in objects]
        self.radius = radius
        self.result = None
        self.phases = []
        self.strip_starts = []  # (x, y, yaw) when each strip began
        self.steer = 0.

    def sonar(self):
        best = None
        for ox, oy in self.objects:
            dx, dy = ox - self.x, oy - self.y
            distance = math.hypot(dx, dy)
            bearing = math.degrees(math.atan2(dx, dy)) - self.yaw
            bearing = (bearing + 180) % 360 - 180
            if distance < 4 and abs(bearing) < math.degrees(math.asin(min(1., self.radius / max(distance, .01)))) + 6:
                best = distance * 100 if best is None else min(best, distance * 100)
        return best

    def sensors(self):
        cm = self.sonar()
        return dict(imu_ready=True, vision_ready=True, yaw_deg=self.yaw % 360, sonar_cm=cm,
                    sonar_state='range' if cm is not None else 'no_echo', obstacles=[],
                    gyro_dps=[.3, .1, .2])

    def run(self, limit_s=400.):
        while self.t < limit_s and self.result is None:
            strip = self.course.strip_index
            reason, steer, _ = self.course.step(self.sensors(), self.t, DT, True)
            if len(self.strip_starts) <= self.course.strip_index:
                self.strip_starts.append((self.x, self.y, self.yaw))
            if not self.phases or self.phases[-1] != self.course.phase:
                self.phases.append(self.course.phase)
            if reason:
                self.result = reason
                break
            self.steer = steer
            rate = math.degrees(SPEED / WHEELBASE * math.tan(math.radians(steer)))
            self.yaw += rate * DT
            self.x += SPEED * DT * math.sin(math.radians(self.yaw))
            self.y += SPEED * DT * math.cos(math.radians(self.yaw))
            self.t += DT
        return self


def test_a_circuit_of_three_strips_with_two_u_turns_finishes_and_reports_no_pet():
    sim = Sim(LawnmowerCourse(*settings(strips=3, strip_m=4.))).run()
    assert sim.result.startswith('Ended: 3 strip(s) of 4 m finished with 0 detour(s)') and 'no pet found' in sim.result
    assert sim.phases.count(UTURN) == 2 and sim.course.strip_index == 2


def test_the_u_turns_alternate_left_then_right_and_reverse_the_direction():
    sim = Sim(LawnmowerCourse(*settings(strips=3, strip_m=4.))).run()
    turns = [text for _, text in sim.course.events if text.startswith(('U-turn left', 'U-turn right'))]
    assert turns[0].startswith('U-turn left') and turns[1].startswith('U-turn right')
    # strip 2 heads back the way it came, strip 3 forward again
    (_, _, yaw1), (_, _, yaw2), (_, _, yaw3) = sim.strip_starts
    assert 150 <= abs(((yaw2 - yaw1) + 180) % 360 - 180) <= 180.5
    assert abs(((yaw3 - yaw1) + 180) % 360 - 180) <= 25


def test_the_strips_are_shifted_sideways_by_about_a_turning_diameter():
    sim = Sim(LawnmowerCourse(*settings(strips=2, strip_m=4.))).run()
    (x1, y1, yaw1), (x2, y2, yaw2) = sim.strip_starts
    a = math.radians(sim.start_yaw)
    side = (x2 - x1) * math.cos(a) - (y2 - y1) * math.sin(a)  # sideways of strip 1's line (right is positive)
    assert -1.5 <= side <= -.6  # a left U-turn puts the next strip to the left


def test_the_circuit_does_not_depend_on_the_starting_heading():
    ends = []
    for start in (0., 100., 300., 359.):
        sim = Sim(LawnmowerCourse(*settings(strips=2, strip_m=4.)), start_yaw=start).run()
        ends.append(sim.result)
    assert all(result.startswith('Ended: 2 strip(s)') for result in ends), ends


def test_an_object_the_sonar_sees_is_swerved_around_inside_a_strip_and_the_circuit_goes_on():
    sim = Sim(LawnmowerCourse(*settings(strips=2, strip_m=6.)), objects=[(3., 0.)]).run()
    assert sim.result.startswith('Ended: 2 strip(s)') and sim.course.detours >= 1, (sim.result, sim.course.events[:8])
    assert any('swerve' in text for _, text in sim.course.events)
    assert any(text.startswith('strip 1/2: swerve') for _, text in sim.course.events)


def test_a_strip_that_reaches_its_end_mid_detour_finishes_the_detour_before_the_u_turn():
    # the object is near the end of the strip, so the rejoin runs past the strip's nominal length
    sim = Sim(LawnmowerCourse(*settings(strips=2, strip_m=4.)), objects=[(3., 0.)]).run()
    assert sim.result.startswith('Ended: 2 strip(s)'), (sim.result, sim.course.events)
    turn = next(text for _, text in sim.course.events if text.startswith('U-turn'))
    assert '1 detour(s) in it' in turn
    assert sim.strip_starts[1][0] is not None


def test_with_no_overrun_a_strip_ending_mid_detour_stops_instead_of_turning():
    sim = Sim(LawnmowerCourse(*settings(strips=2, strip_m=4., overrun_m=0.)), objects=[(3., 0.)]).run()
    assert sim.result.startswith('Ended:') and 'before rejoining' in sim.result and '(strip 1 of 2)' in sim.result
    assert UTURN not in sim.phases


# ---- the U-turn's own fail-safes ----------------------------------------------------------------------------------

def feed_until_turn(course):
    """Drive strip 1 straight (constant heading) until the U-turn starts; returns the time."""
    t = 0.
    base = dict(imu_ready=True, vision_ready=True, yaw_deg=100., sonar_cm=None, sonar_state='no_echo', obstacles=[])
    while course.phase != UTURN and t < 60:
        reason, _, _ = course.step(dict(base), t, DT, True)
        assert reason is None, reason
        t += DT
    assert course.phase == UTURN
    return t, base


def test_a_heading_that_does_not_follow_the_steering_stops_the_u_turn():
    course = LawnmowerCourse(*settings(strips=2, strip_m=3.))
    t, base = feed_until_turn(course)
    reason = None
    for _ in range(40):  # the gyro heading never changes
        t += DT
        reason, steer, _ = course.step(dict(base), t, DT, True)
        if reason:
            break
    assert reason and 'heading did not follow the steering in the U-turn' in reason


def test_a_close_object_stops_the_u_turn():
    course = LawnmowerCourse(*settings(strips=2, strip_m=3.))
    t, base = feed_until_turn(course)
    reason, _, _ = course.step(dict(base, sonar_cm=45., sonar_state='range'), t + DT, DT, True)
    assert reason == 'Stopped: sonar 45 cm during the U-turn'


def test_a_missing_gyro_or_camera_stops_the_u_turn():
    course = LawnmowerCourse(*settings(strips=2, strip_m=3.))
    t, base = feed_until_turn(course)
    assert course.step(dict(base, imu_ready=False), t + DT, DT, True)[0] == 'Stopped: fresh gyro heading required'
    assert 'camera' in course.step(dict(base, vision_ready=False), t + 2 * DT, DT, True)[0]
    assert 'timing gap' in course.step(dict(base), t + 3 * DT, 1.0, True)[0]


def test_a_frozen_gyro_stops_the_u_turn():
    course = LawnmowerCourse(*settings(strips=2, strip_m=3.))
    t, base = feed_until_turn(course)
    reason = None
    for i in range(20):
        reason, _, _ = course.step(dict(base, gyro_dps=[0., 0., 0.]), t + DT * (i + 1), DT, True)
        if reason:
            break
    assert reason and 'gyro frozen' in reason


def test_a_turn_that_never_completes_stops_at_the_distance_limit():
    course = LawnmowerCourse(*settings(strips=2, strip_m=3., turn_max_m=1.5))
    t, base = feed_until_turn(course)
    yaw = 100.
    reason = None
    for i in range(80):  # turns, but far too slowly to ever finish: 0.5 deg per cycle
        yaw -= .5
        t += DT
        reason, _, _ = course.step(dict(base, yaw_deg=yaw), t, DT, True)
        if reason:
            break
    assert reason and 'did not complete' in reason or 'did not follow' in reason


# ---- the wrapper offers what the dashboard test reads ---------------------------------------------------------------

def test_the_course_reports_strip_and_phase_in_its_snapshot():
    course = LawnmowerCourse(*settings(strips=3, strip_m=3.))
    t, base = feed_until_turn(course)
    row = course.snapshot()
    assert row['phase'] == UTURN and row['strip'] == 1 and row['strips'] == 3 and 'turned' in row


def test_the_sonar_hold_for_a_pet_carries_into_the_next_strip():
    course = LawnmowerCourse(*settings(strips=2, strip_m=3.))
    course.sonar_hold = True
    assert course.strip.sonar_hold is True
    t, base = feed_until_turn(course)
    yaw = 100.
    for _ in range(80):
        yaw -= 4.
        t += DT
        reason, _, _ = course.step(dict(base, yaw_deg=yaw), t, DT, True)
        assert reason is None, reason
        if course.phase != UTURN:
            break
    assert course.strip_index == 1 and course.strip.sonar_hold is True


def test_detours_and_max_offset_add_up_across_strips():
    sim = Sim(LawnmowerCourse(*settings(strips=2, strip_m=6.)), objects=[(3., 0.)]).run()
    assert sim.course.detours == 1 and .3 <= sim.course.max_offset <= 1.5


@pytest.mark.parametrize('changes', [dict(strips=0), dict(strips=13), dict(strips=2.5), dict(strip_m=2.), dict(strip_m=31.),
                                     dict(turn_steer_deg=5.), dict(turn_deg=60.), dict(turn_max_m=1.), dict(overrun_m=-1.),
                                     dict(turn_check_m=5.)])
def test_bad_lawnmower_settings_are_rejected(changes):
    with pytest.raises(ValueError):
        LawnmowerSettings(**changes).validate()


def test_a_normal_detour_course_is_unchanged_by_the_overrun_setting():
    assert DetourSettings().finish_grace_m == 0.
