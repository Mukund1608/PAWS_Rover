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
                 left_steer_scale=1., wall_blind_deg=None):
        self.course = DetourCourse(settings or DetourSettings())
        self.boxes, self.wall_y, self.yaw_sign, self.sonar_on, self.speed = boxes, wall_y, yaw_sign, sonar, speed
        self.left_steer_scale = left_steer_scale  # 0 = the wheels will not steer left at all (broken servo/linkage)
        self.wall_blind_deg = wall_blind_deg  # the wall gives no echo when the beam hits it more than this far off square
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
            self.steer = steering * (self.left_steer_scale if steering < 0 else 1.)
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


def test_object_only_the_sonar_sees_is_not_swerved_around_but_stops_at_60_cm():
    sim = Sim([Box(0, 3.0, visible=False)], wall_y=12.).run()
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
