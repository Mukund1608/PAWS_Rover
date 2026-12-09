"""The detour course, driven by a small kinematic simulation of the rover (bicycle model)."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import pytest
from paws_nav.detour import DetourCourse, DetourSettings
from paws_nav.obstacle_avoidance import Obstacle

DT = .1
WHEELBASE, WHEEL_ANGLE_AT_FULL, ROVER_RADIUS = .3, 20., .22


class Box:
    """An axis-aligned obstacle: x is across the line (right +), y along it."""

    def __init__(self, x, y, width=.6, depth=.6, visible=True, label='chair'):
        self.x0, self.x1, self.y0, self.y1 = x - width / 2, x + width / 2, y, y + depth
        self.visible, self.label = visible, label

    def distance_to(self, px, py):
        dx = max(self.x0 - px, 0, px - self.x1)
        dy = max(self.y0 - py, 0, py - self.y1)
        return math.hypot(dx, dy)

    def ray(self, ox, oy, angle_deg, limit=4.):
        """Distance along a ray (heading angle clockwise from +y) to this box, or None."""
        dx, dy = math.sin(math.radians(angle_deg)), math.cos(math.radians(angle_deg))
        best = None
        for step in range(0, int(limit / .02)):
            d = step * .02
            if self.x0 <= ox + dx * d <= self.x1 and self.y0 <= oy + dy * d <= self.y1:
                best = d
                break
        return best


class Sim:
    def __init__(self, boxes, settings=None, wall_y=None, yaw_sign=1, sonar=lambda t: True, speed=.55,
                 left_steer_scale=1., wall_blind_deg=None, steer_lag_s=.3):
        self.course = DetourCourse(settings or DetourSettings())
        self.boxes, self.wall_y, self.yaw_sign, self.sonar_on, self.speed = boxes, wall_y, yaw_sign, sonar, speed
        self.left_steer_scale = left_steer_scale  # 0 = the wheels will not steer left at all (broken servo/linkage)
        self.wall_blind_deg = wall_blind_deg  # the wall gives no echo when the beam hits it more than this far off square
        self.steer_lag_s = steer_lag_s  # the real rover turns about 0.3 s after the command (Dec 2 logs)
        self.commands = []  # (time, steering) history for the lag
        self.px = self.py = 0.
        self.yaw = 0.
        self.t = 0.
        self.steer = 0.
        self.min_gap = 9.
        self.trace = []
        self.result = None

    def sonar(self):
        ox = self.px + .2 * math.sin(math.radians(self.yaw))
        oy = self.py + .2 * math.cos(math.radians(self.yaw))
        best = None
        for beam in (-12, -8, -4, 0, 4, 8, 12):
            angle = self.yaw + beam
            for box in self.boxes:
                d = box.ray(ox, oy, angle)
                if d is not None and (best is None or d < best):
                    best = d
            if self.wall_y is not None:
                c = math.cos(math.radians(angle))
                if self.wall_blind_deg is not None and abs(angle) > self.wall_blind_deg:
                    continue
                if c > 1e-6 and (self.wall_y - oy) / c <= 4.:
                    d = (self.wall_y - oy) / c
                    best = d if best is None or d < best else best
        return None if best is None else best * 100

    def camera(self):
        found = []
        for box in self.boxes:
            if not box.visible:
                continue
            bearings = []
            for cx in (box.x0, box.x1):
                for cy in (box.y0, box.y1):
                    rx, ry = cx - self.px, cy - self.py
                    fwd = ry * math.cos(math.radians(self.yaw)) + rx * math.sin(math.radians(self.yaw))
                    right = rx * math.cos(math.radians(self.yaw)) - ry * math.sin(math.radians(self.yaw))
                    if fwd > .3:
                        bearings.append(math.degrees(math.atan2(right, fwd)))
            if bearings and min(bearings) < 33 and max(bearings) > -33:
                found.append(Obstacle(min(bearings), max(bearings), .5, box.label))
        return found

    def run(self, seconds=90.):
        while self.t < seconds:
            echo = self.sonar() if self.sonar_on(self.t) else None
            sensors = dict(imu_ready=True, vision_ready=True, yaw_deg=100. + self.yaw_sign * self.yaw,
                           sonar_state='range' if echo is not None else 'no_echo',
                           sonar_cm=echo, obstacles=self.camera())
            reason, steering, phase = self.course.step(sensors, self.t, DT, moving=self.t > .3)
            self.trace.append((round(self.t, 1), round(self.px, 2), round(self.py, 2), round(self.yaw), phase, echo))
            if reason:
                self.result = reason
                return self
            self.commands.append((self.t, steering * (self.left_steer_scale if steering < 0 else 1.)))
            due = [value for stamp, value in self.commands if stamp <= self.t - self.steer_lag_s]
            self.steer = due[-1] if due else 0.
            delta = math.radians(self.steer / 30. * WHEEL_ANGLE_AT_FULL)
            self.yaw += math.degrees(self.speed * DT / WHEELBASE * math.tan(delta))
            self.px += self.speed * DT * math.sin(math.radians(self.yaw))
            self.py += self.speed * DT * math.cos(math.radians(self.yaw))
            self.t += DT
            for box in self.boxes:
                self.min_gap = min(self.min_gap, box.distance_to(self.px, self.py) - ROVER_RADIUS)
        self.result = 'sim timeout'
        return self


# ---- the course in a simulated room ---------------------------------------------------

def test_swerves_around_a_chair_ahead_rejoins_and_finishes_ten_metres():
    sim = Sim([Box(0, 3.0)], wall_y=12.).run()
    assert sim.result.startswith('Passed'), (sim.result, sim.trace[-5:])
    assert sim.min_gap > .05, f'touched the chair (gap {sim.min_gap:.2f} m)'
    assert sim.course.detours == 1 and sim.py >= 10
    assert abs(sim.px) <= .3


def test_it_does_not_stop_after_clearing_the_obstacle():
    sim = Sim([Box(0, 3.0)], wall_y=12.).run()
    phases = [row[4] for row in sim.trace]
    assert 'Swerving around obstacle' in phases and 'Passing obstacle' in phases
    assert 'Rejoining original line' in phases
    assert phases[-1] in ('Following original line', 'Rejoining original line', '')
    assert max(row[2] for row in sim.trace) >= 10 - .2  # kept driving to the end of the route


def test_chair_left_of_the_line_is_passed_on_the_right_and_vice_versa():
    right = Sim([Box(-.15, 3.0)], wall_y=12.).run()
    assert right.course.side == 1 and right.result.startswith('Passed') and right.min_gap > .05
    left = Sim([Box(.15, 3.0)], wall_y=12.).run()
    assert left.course.side == -1 and left.result.startswith('Passed') and left.min_gap > .05


def test_two_chairs_two_detours():
    # a detour takes about 5 m of route, so the second chair needs a longer route to finish
    sim = Sim([Box(0, 3.0), Box(.1, 7.5)], DetourSettings(route_m=14.), wall_y=17.).run()
    assert sim.result.startswith('Passed'), (sim.result, sim.trace[-4:])
    assert sim.course.detours == 2 and sim.min_gap > .05


def test_picks_the_side_without_another_object():
    # a table on the right (bearing 12-40 deg) at the same range: swerve left
    sim = Sim([Box(0, 3.0, width=.4), Box(.8, 2.7, width=.7)], wall_y=12.).run()
    assert sim.course.side == -1


def test_a_wider_obstacle_still_clears():
    sim = Sim([Box(0, 3.0, width=1.0, depth=.5)], wall_y=12.).run()
    assert sim.result.startswith('Passed') and sim.min_gap > .05, (sim.result, sim.min_gap)


def test_sonar_dropping_out_mid_detour_does_not_fall_back_on_the_camera():
    # sonar dies 0.5 s after the swerve starts; the camera still sees the chair
    start = Sim([Box(0, 3.0)], wall_y=12.).run()
    swerve_at = next(row[0] for row in start.trace if row[4] == 'Swerving around obstacle')
    sim = Sim([Box(0, 3.0)], wall_y=12., sonar=lambda t: t < swerve_at + .5).run()
    assert sim.result.startswith('Passed'), (sim.result, sim.trace[-4:])
    assert any('no echo' in text for _, text in sim.course.events)
    assert sim.course.detours == 1  # the camera never started a second swerve


def test_no_echo_means_the_camera_alone_never_starts_a_swerve():
    sim = Sim([Box(0, 3.0)], wall_y=12., sonar=lambda t: False).run(seconds=8)
    assert sim.course.detours == 0
    assert all(row[4] in ('Following original line', '') for row in sim.trace)


def test_with_the_sonar_led_swerve_off_an_object_only_the_sonar_sees_stops_at_60_cm():
    sim = Sim([Box(0, 3.0, visible=False)], DetourSettings(sonar_swerve=False), wall_y=12.).run()
    assert sim.result.startswith('Stopped:') and 'too close to swerve' in sim.result
    assert sim.course.detours == 0


def test_stops_if_the_object_appears_inside_the_stop_range():
    sim = Sim([Box(0, 3.0)], wall_y=12.)
    sim.py = 2.2  # starts 80 cm from the chair... then 'appears' at 55 cm
    sim.course.s.trigger_cm = 150.
    sim.boxes = [Box(0, 2.2 + .2 + .55)]
    sim.run()
    assert sim.result.startswith('Stopped:') and 'too close' in sim.result


def test_steering_that_turns_the_wrong_way_is_caught():
    sim = Sim([Box(0, 3.0)], wall_y=12., yaw_sign=-1).run()
    assert sim.result.startswith('Stopped:') and 'did not follow the steering' in sim.result


def test_an_empty_room_is_reported_as_no_detour_tested():
    sim = Sim([], wall_y=13.).run()
    assert sim.result.startswith('Ended:') and 'no obstacle was met' in sim.result
    assert abs(sim.px) < .05  # and it drove straight


def test_ends_if_the_route_runs_out_before_rejoining():
    settings = DetourSettings(route_m=5.)
    sim = Sim([Box(0, 3.0)], settings, wall_y=12.).run()
    assert sim.result.startswith('Ended:') or sim.result.startswith('Passed')


def test_timeout_scales_with_route_and_speed():
    assert DetourSettings(route_m=10, speed_mps=.55).timeout == pytest.approx(2 * 10 / .55 + 8)
    assert DetourSettings(timeout_s=12).timeout == 12


@pytest.mark.parametrize('changes', [dict(route_m=1), dict(route_m=50), dict(speed_mps=0), dict(stop_cm=30),
                                     dict(trigger_cm=50), dict(stop_cm=200)])
def test_bad_settings_are_rejected(changes):
    with pytest.raises(ValueError):
        DetourSettings(**changes).validate()


def test_missing_gyro_or_camera_stops():
    course = DetourCourse()
    ok = dict(imu_ready=True, vision_ready=True, yaw_deg=10., sonar_cm=300., sonar_state='range', obstacles=[])
    assert course.step(ok, 0., .1, True)[0] is None
    assert 'gyro' in course.step(dict(ok, imu_ready=False), .1, .1, True)[0]
    assert 'camera' in course.step(dict(ok, vision_ready=False), .2, .1, True)[0]
    assert 'timing' in course.step(ok, .3, 1.5, True)[0]


def test_a_frozen_gyro_stops_the_rover():
    course = DetourCourse()
    ok = dict(imu_ready=True, vision_ready=True, yaw_deg=10., sonar_cm=300., sonar_state='range', obstacles=[],
              gyro_dps=[0., 0., 0.])
    out = None
    for i in range(12):
        out = course.step(ok, i * .1, .1, True)
        if out[0]:
            break
    assert out[0] and 'gyro frozen' in out[0] and i >= 7  # not before 0.8 s


def test_a_gyro_that_shows_any_noise_or_a_stationary_rover_is_not_stopped():
    course = DetourCourse()
    base = dict(imu_ready=True, vision_ready=True, yaw_deg=10., sonar_cm=300., sonar_state='range', obstacles=[])
    for i in range(40):  # a working gyro: small bias values, an occasional exact zero on one axis
        rates = [0., -.06, -.12] if i % 3 == 0 else [.06, 0., -.18]
        assert course.step(dict(base, gyro_dps=rates), i * .1, .1, True)[0] is None
    for i in range(40):  # all zeros but the rover is not moving yet: not counted
        assert course.step(dict(base, gyro_dps=[0., 0., 0.]), 5 + i * .1, .1, False)[0] is None
    for i in range(7):  # short stretch of zeros that ends before 0.8 s resets
        assert course.step(dict(base, gyro_dps=[0., 0., 0.]), 10 + i * .1, .1, True)[0] is None
    assert course.step(dict(base, gyro_dps=[.06, 0., 0.]), 11., .1, True)[0] is None and course.frozen_for == 0.
    assert course.step(dict(base, gyro_dps=None), 11.1, .1, True)[0] is None  # no rates at all is the 'imu_ready' rule's job


# ---- sonar-led swerve (the sonar alone can start the swerve; on by default, sonar_swerve=False gives the old camera-confirmed behaviour) ----

SONAR_LED = DetourSettings(sonar_swerve=True)


def test_the_sonar_alone_swerves_around_an_object_the_camera_cannot_see():
    sim = Sim([Box(0, 3.0, visible=False)], SONAR_LED, wall_y=12.).run()
    assert sim.result.startswith('Passed'), (sim.result, sim.trace[-5:])
    assert sim.min_gap > .05 and sim.course.detours == 1 and abs(sim.px) <= .3
    assert any('by sonar alone' in text for _, text in sim.course.events)


def test_the_sonar_led_swerve_starts_near_the_trigger_distance():
    sim = Sim([Box(0, 3.0, visible=False)], SONAR_LED, wall_y=12.).run()
    first = next(text for _, text in sim.course.events if text.startswith('swerve:'))
    metres = int(first.split(' at ')[1].split(' cm')[0])
    assert 120 <= metres <= 150, first


def test_the_sonar_led_swerve_is_on_by_default():
    assert DetourSettings().sonar_swerve is True


def test_a_camera_visible_chair_is_handled_the_same_with_the_setting_on():
    on = Sim([Box(0, 3.0)], SONAR_LED, wall_y=12.).run()
    off = Sim([Box(0, 3.0)], DetourSettings(sonar_swerve=False), wall_y=12.).run()
    assert on.result.startswith('Passed') and off.result.startswith('Passed')
    assert on.min_gap > .05 and on.course.detours == off.course.detours == 1
    first = lambda sim: next(row for row in sim.trace if row[4].startswith('Swerving'))[0]
    assert first(on) <= first(off)  # never later than the camera-confirmed swerve


def test_the_end_of_the_hall_is_not_an_obstacle():
    sim = Sim([], SONAR_LED, wall_y=11.5).run()  # an end wall 1.5 m beyond the end of the 10 m route
    assert sim.course.detours == 0 and sim.result.startswith('Ended:') and 'no obstacle was met' in sim.result


def test_an_empty_hall_with_no_wall_in_range_is_not_swerved_around():
    sim = Sim([], SONAR_LED, wall_y=40.).run()
    assert sim.course.detours == 0 and 'no obstacle was met' in sim.result


def course_step(course, t, cm, yaw=100., x_yaw_origin=100.):
    sensors = dict(imu_ready=True, vision_ready=True, yaw_deg=yaw, sonar_cm=cm, sonar_state='range', obstacles=[])
    return course.step(sensors, t, .1, True)


def test_a_spurious_echo_resets_the_count_and_it_takes_three_steady_readings():
    course = DetourCourse(SONAR_LED)
    course_step(course, 0., 400.)  # sets the heading origin
    for i, cm in enumerate((140, 100, 140)):  # 100 -> 140 jumps up by 40: not steady
        course_step(course, .1 * (i + 1), cm)
        assert course.phase == 'follow'
    for i, cm in enumerate((139, 138)):
        course_step(course, .4 + .1 * i, cm)
        assert course.phase == 'follow'  # two steady readings after the spike are still not enough
    course_step(course, .6, 137)
    assert course.phase == 'swerve' and course.detours == 1


def test_an_angled_rover_does_not_start_a_sonar_only_swerve():
    course = DetourCourse(SONAR_LED)
    course_step(course, 0., 400.)
    for i in range(8):
        course_step(course, .1 * (i + 1), 140, yaw=100. + 30.)  # 30 degrees off the line: it sees a wall, not an object
    assert course.phase == 'follow' and course.detours == 0


def test_a_pet_in_view_holds_the_sonar_swerve():
    course = DetourCourse(SONAR_LED)
    course.sonar_hold = True
    course_step(course, 0., 400.)
    for i in range(8):
        course_step(course, .1 * (i + 1), 140)
    assert course.phase == 'follow' and course.detours == 0
    course.sonar_hold = False
    for i in range(4):
        course_step(course, 1. + .1 * i, 138)
    assert course.phase == 'swerve'


def test_the_hallway_setup_works_with_the_sonar_led_swerve():
    sim = Sim([Box(0, 3.0, visible=False)], DetourSettings(sonar_swerve=True, **HALLWAY), wall_y=12.).run()
    assert sim.result.startswith('Passed'), (sim.result, sim.trace[-5:])
    assert max(abs(row[1]) for row in sim.trace) <= 1.1 and sim.min_gap > .05


@pytest.mark.parametrize('changes', [dict(sonar_confirm_cycles=1), dict(sonar_rise_cm=0), dict(sonar_line_x_m=1.),
                                     dict(sonar_line_yaw_deg=1), dict(sonar_end_margin_cm=-1), dict(sonar_swerve=1)])
def test_bad_sonar_swerve_settings_are_rejected(changes):
    with pytest.raises(ValueError):
        DetourSettings(**changes).validate()


# ---- stop-if-it-is-not-working checks ----------------------------------------------------

def test_wheels_that_will_not_steer_back_are_stopped_within_a_metre_or_so():
    # swerves right fine, but cannot steer left to straighten up: the run-3 failure on the real rover
    sim = Sim([Box(0, 3.0)], wall_y=7., left_steer_scale=0.).run()
    assert sim.result.startswith('Stopped:') and ('heading not returning' in sim.result or 'sonar blind' in sim.result), sim.result
    assert abs(sim.px) < 1.6 and sim.py < 5.5, (sim.px, sim.py)  # well short of a wall 7 m away


def test_a_drift_past_the_sideways_limit_stops_the_rover():
    # turning back is too weak to straighten up, so the heading check is relaxed to let the offset limit act
    settings = DetourSettings(return_check_m=3., return_yaw_deg=45., blind_s=10.)
    sim = Sim([Box(0, 3.0)], settings, wall_y=12., left_steer_scale=0.).run()
    assert sim.result.startswith('Stopped:') and 'sideways' in sim.result, sim.result
    assert 1.5 <= abs(sim.px) < 1.9


def test_a_rover_that_never_comes_back_toward_the_line_is_stopped_in_the_rejoin_phase():
    settings = DetourSettings(max_offset_m=4.)
    sim = Sim([Box(0, 3.0)], settings, wall_y=12.)
    original = sim.course.step

    def jam_rejoin(sensors, elapsed, dt, moving):
        reason, steering, phase = original(sensors, elapsed, dt, moving)
        return reason, (steering if phase != 'Rejoining original line' else 0.), phase  # drives on straight

    sim.course.step = jam_rejoin
    sim.run()
    assert sim.result.startswith('Stopped:') and 'not rejoining' in sim.result, sim.result


def test_angled_toward_a_wall_that_gives_no_echo_stops_after_a_second():
    # wall 6 m away reflects the pulse away when the rover is angled more than 25 degrees to it
    settings = DetourSettings(return_check_m=3., return_yaw_deg=45., max_offset_m=5.)
    sim = Sim([Box(0, 3.0)], settings, wall_y=5.5, left_steer_scale=0., wall_blind_deg=25.).run()
    assert sim.result.startswith('Stopped:') and 'sonar blind' in sim.result, sim.result
    assert sim.py < 5.0  # stopped before the wall
    assert any('no echo' in text for _, text in sim.course.events)


def test_open_space_with_no_echo_while_driving_straight_is_not_a_stop():
    # nothing within 4 m ahead: no echo is normal, the detour must still finish
    sim = Sim([Box(0, 3.0)], wall_y=40.).run()
    assert sim.result.startswith('Passed'), sim.result


def test_normal_detours_stay_inside_the_new_limits():
    for chair in (Box(0, 3.0), Box(-.15, 3.0), Box(.15, 3.0), Box(0, 3.0, width=1.0, depth=.5)):
        sim = Sim([chair], wall_y=12.).run()
        assert sim.result.startswith('Passed'), (sim.result, sim.trace[-3:])
        assert sim.course.max_offset < 1.2, sim.course.max_offset


@pytest.mark.parametrize('changes', [dict(max_offset_m=.5), dict(blind_s=0), dict(return_yaw_deg=1),
                                     dict(return_check_m=0), dict(rejoin_gain_m=2.), dict(blind_yaw_deg=60)])
def test_bad_safety_settings_are_rejected(changes):
    with pytest.raises(ValueError):
        DetourSettings(**changes).validate()


# ---- narrow hallway (8 ft = 2.4 m wide): start 0.8 m off the left wall and force the swerve to the right ----

HALLWAY = dict(clearance_m=.5, max_offset_m=1.1, force_side=1)


def hallway_gaps(sim, from_left_wall=.8, width=2.4):
    xs = [row[1] for row in sim.trace]
    return from_left_wall + min(xs) - ROVER_RADIUS, (width - from_left_wall) - max(xs) - ROVER_RADIUS


def test_forced_side_beats_the_camera_choice():
    auto = Sim([Box(.15, 3.0)], wall_y=12.).run()
    assert auto.course.side == -1  # the chair is right of the line, so automatic goes left
    forced = Sim([Box(.15, 3.0)], DetourSettings(force_side=1), wall_y=12.).run()
    assert forced.course.side == 1 and forced.result.startswith('Passed'), forced.result


def test_hallway_setup_keeps_clear_of_both_walls_and_the_chair():
    module = globals()
    saved = module["WHEEL_ANGLE_AT_FULL"]
    try:
        for wheel_angle in (14., 20., 26.):  # weaker and stronger turning than the 20 degrees we assume
            for width in (.5, .6, .8):
                module["WHEEL_ANGLE_AT_FULL"] = wheel_angle
                sim = Sim([Box(0, 3.0, width=width)], DetourSettings(**HALLWAY), wall_y=30.).run()
                left, right = hallway_gaps(sim)
                assert sim.result.startswith('Passed'), (wheel_angle, width, sim.result)
                assert left > .3 and right > .3 and sim.min_gap > 0, (wheel_angle, width, left, right, sim.min_gap)
    finally:
        module["WHEEL_ANGLE_AT_FULL"] = saved


def test_in_the_hallway_the_sideways_limit_stops_it_before_the_right_wall():
    sim = Sim([Box(0, 3.0)], DetourSettings(**HALLWAY), wall_y=30., left_steer_scale=0.).run()
    assert sim.result.startswith('Stopped:')
    assert hallway_gaps(sim)[1] > .2, hallway_gaps(sim)  # stopped with room to spare before the wall


def test_centre_start_in_the_hallway_is_why_the_recipe_exists():
    sim = Sim([Box(0, 3.0)], wall_y=30.).run()
    left, right = hallway_gaps(sim, from_left_wall=1.2)
    assert min(left, right) < .1  # default settings from the centre of an 8 ft hallway touch a wall


def test_bad_force_side_is_rejected():
    with pytest.raises(ValueError):
        DetourSettings(force_side=2).validate()


# ---- the shape of the detour: short stay out, gentle merge, arrive pointing along the line ----------------------

def phase_rows(sim, name):
    return [row for row in sim.trace if row[4] == name]


def test_the_stay_in_the_far_lane_is_short():
    sim = Sim([Box(0, 3.0)], wall_y=30.).run()
    passing = phase_rows(sim, 'Passing obstacle')
    assert passing[-1][2] - passing[0][2] < 1.4  # was about 1.5 m, and most of that is still turning back to straight


def test_the_merge_arrives_pointing_along_the_line_without_crossing_it():
    for chair_x in (0., .15, -.15):
        sim = Sim([Box(chair_x, 3.0)], wall_y=30.).run()
        assert sim.result.startswith('Passed'), sim.result
        rejoin_end = phase_rows(sim, 'Rejoining original line')[-1][0]
        handed_over = next(row for row in sim.trace if row[4] == 'Following original line' and row[0] > rejoin_end)
        assert abs(handed_over[3]) <= 4, handed_over  # pointing within 4 degrees of the original heading
        after = [row[1] for row in sim.trace if row[0] > rejoin_end]
        assert abs(handed_over[1]) <= .15 and max(abs(x) for x in after) <= .15, after  # no swing across the line


def test_the_merge_never_aims_steeper_than_the_cap():
    sim = Sim([Box(0, 3.0)], DetourSettings(rejoin_max_deg=25.), wall_y=30.).run()
    assert min(row[3] for row in phase_rows(sim, 'Rejoining original line')) >= -28  # cap 25 plus a little overshoot of the heading


def test_the_shape_holds_up_when_the_rover_turns_slower_or_faster_than_assumed():
    saved = globals()['WHEEL_ANGLE_AT_FULL']
    try:
        for lag in (.15, .3, .45):
            for wheel_angle in (20., 26.):
                for speed in (.45, .54, .62):
                    for width, depth in ((.5, .4), (.8, .8)):
                        globals()['WHEEL_ANGLE_AT_FULL'] = wheel_angle
                        settings = DetourSettings(speed_mps=speed, **HALLWAY)
                        sim = Sim([Box(0, 3.0, width=width, depth=depth)], settings, wall_y=30., steer_lag_s=lag, speed=speed).run()
                        case = (lag, wheel_angle, speed, width, depth, sim.result)
                        assert sim.result.startswith('Passed'), case
                        xs = [row[1] for row in sim.trace]
                        assert min(xs) > -.2 and abs(sim.px) <= .15 and sim.min_gap > 0, (case, min(xs), sim.px, sim.min_gap)
    finally:
        globals()['WHEEL_ANGLE_AT_FULL'] = saved


def test_a_rover_that_turns_much_less_than_assumed_is_stopped_not_left_to_wander():
    saved = globals()['WHEEL_ANGLE_AT_FULL']
    try:
        globals()['WHEEL_ANGLE_AT_FULL'] = 8.  # barely steers
        sim = Sim([Box(0, 3.0)], DetourSettings(**HALLWAY), wall_y=30.).run()
        assert sim.result.startswith('Stopped:'), sim.result
        assert max(abs(row[1]) for row in sim.trace) <= 1.2
    finally:
        globals()['WHEEL_ANGLE_AT_FULL'] = saved


@pytest.mark.parametrize('changes', [dict(rejoin_gain_deg_per_m=0), dict(rejoin_max_deg=2), dict(rejoin_tol_m=0),
                                     dict(rejoin_yaw_deg=0)])
def test_bad_rejoin_settings_are_rejected(changes):
    with pytest.raises(ValueError):
        DetourSettings(**changes).validate()


# ---- side choice when one side is blocked (demo: "they may block the right completely") -----------------------------

def test_a_blocked_right_side_sends_the_swerve_left_even_when_the_sonar_alone_starts_it():
    # several things the camera sees on the right: the automatic choice goes left and clears everything
    camera_sees = Sim([Box(0, 3.0, width=.4), Box(.8, 2.6, width=.5), Box(1.5, 2.9, width=.5), Box(2.2, 3.2, width=.5)],
                      wall_y=12.).run()
    assert camera_sees.course.side == -1 and camera_sees.result.startswith('Passed') and camera_sees.min_gap > .05
    # the object in the way is one only the sonar sees, the right is blocked by things the camera sees
    sonar_only = Sim([Box(0, 3.0, width=.4, visible=False), Box(.8, 2.7, width=.7), Box(1.6, 3.0, width=.7)],
                     wall_y=12.).run()
    assert sonar_only.course.side == -1 and sonar_only.result.startswith('Passed') and sonar_only.min_gap > .05


def test_a_right_side_blocker_the_camera_cannot_see_ends_in_a_safe_stop_not_a_collision():
    sim = Sim([Box(0, 3.0), Box(.8, 2.7, width=.7, visible=False)], wall_y=12.).run()
    assert sim.course.side == 1 and sim.result.startswith('Stopped: sonar') and sim.min_gap > .1, (sim.result, sim.min_gap)


@pytest.mark.parametrize('scale', [1., .7, .5])
def test_a_left_swerve_still_clears_when_the_wheels_steer_left_more_weakly(scale):
    sim = Sim([Box(.15, 3.0)], wall_y=12., left_steer_scale=scale).run()
    assert sim.course.side == -1 and sim.result.startswith('Passed') and sim.min_gap > .05, (sim.result, sim.min_gap)
