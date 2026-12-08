"""The detour course, driven by a small kinematic simulation of the rover (bicycle model)."""
from collections import deque
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import pytest
from paws_nav.detour import DetourCourse, DetourSettings
from paws_nav.obstacle_avoidance import Obstacle

DT = .1
WHEELBASE, WHEEL_ANGLE_AT_FULL, ROVER_RADIUS = .3, 20., .325 / 2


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
    def __init__(self, boxes, settings=None, wall_y=None, yaw_sign=1, sonar=lambda t: True, speed=.55, steer_lag_ticks=0):
        self.course = DetourCourse(settings or DetourSettings())
        self.boxes, self.wall_y, self.yaw_sign, self.sonar_on, self.speed = boxes, wall_y, yaw_sign, sonar, speed
        self.px = self.py = 0.
        self.yaw = 0.
        self.t = 0.
        self.steer = 0.
        self.steering_queue = deque([0.] * steer_lag_ticks)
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
            self.steering_queue.append(steering)
            self.steer = self.steering_queue.popleft()
            delta = math.radians(steering / 30. * WHEEL_ANGLE_AT_FULL)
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


def test_frozen_gyro_stops_while_driving_with_imu_ready():
    # Run 052725 reported a valid heading while all three raw rates stayed zero.
    course = DetourCourse()
    sensors = dict(imu_ready=True, vision_ready=True, yaw_deg=40.,
                   gyro_dps=[0., 0., 0.], sonar_state='range', sonar_cm=300., obstacles=[])
    dt = .125
    for tick in range(8):
        assert course.step(sensors, tick * dt, dt, moving=False)[0] is None
    for tick in range(8, 14):  # first 0.75 s of driving
        assert course.step(sensors, tick * dt, dt, moving=True)[0] is None
    reason, steering, _ = course.step(sensors, 14 * dt, dt, moving=True)
    assert reason and 'gyro' in reason.lower()
    assert steering == 0.


def test_adaptive_detour_varies_offset_with_width_and_pass_length_with_depth():
    narrow = Sim([Box(0, 3, width=.3)], wall_y=14).run()
    short = Sim([Box(0, 3)], wall_y=14).run()
    long = Sim([Box(0, 3, depth=2.5)], wall_y=14).run()
    assert all(sim.result.startswith('Passed') and sim.min_gap > .05
               for sim in (narrow, short, long))
    assert narrow.course.max_offset < short.course.max_offset
    assert long.course.max_offset == pytest.approx(short.course.max_offset, abs=.10)

    def rejoin_y(sim):
        return next(y for _, _, y, _, phase, _ in sim.trace if phase == 'Rejoining original line')

    assert rejoin_y(long) > rejoin_y(short) + 1
    assert rejoin_y(long) >= long.course.pass_until_y


def test_detour_stops_if_required_clearance_exceeds_hallway_limit():
    course = DetourCourse(DetourSettings(force_side=1, max_offset_m=.55))
    obstacle = Obstacle(-12, 12, .75, 'chair')
    reason = course.start_swerve([obstacle], [obstacle], 140, 0)
    assert 'clearance exceeds the sideways limit' in reason
    assert course.detours == 0


def test_unclassified_bin_uses_only_the_side_with_observed_floor():
    import numpy as np
    from paws_nav.ground_clearance import GroundView

    x = np.linspace(-1.4, 1.4, 57)
    y = np.linspace(.25, 2.25, 41)
    floor = np.ones((len(y), len(x)), dtype=bool)
    floor[np.ix_((y >= 1.30) & (y <= 1.55), abs(x) <= .2)] = False
    floor[:, x < -.3] = False
    course = DetourCourse()
    sensors = dict(imu_ready=True, vision_ready=True, yaw_deg=0.,
                   sonar_cm=145, sonar_state='range', obstacles=[],
                   ground_view=GroundView(x, y, floor))
    sensors['ground_frame_id'] = 10
    assert course.step(sensors, 0., 0., False)[0] is None
    assert course.step(sensors, .1, .1, False)[1] == 0
    sensors['ground_frame_id'] = 11
    reason, steer, _ = course.step(sensors, .2, .1, False)
    assert reason is None and steer > 0 and course.ground_detour
    assert course.tracked_label == 'unclassified obstacle'
    sensors['ground_view'] = None
    reason, steer, _ = course.step(sensors, .3, .1, False)
    assert 'fresh free-space segmentation required' in reason and steer == 0


def test_unclassified_detour_does_not_start_without_visible_side_clearance():
    import numpy as np
    from paws_nav.ground_clearance import GroundView

    x = np.linspace(-1.4, 1.4, 57)
    y = np.linspace(.25, 2.25, 41)
    floor = np.ones((len(y), len(x)), dtype=bool)
    floor[np.ix_((y >= 1.30) & (y <= 1.55), abs(x) <= .2)] = False
    floor[:, abs(x) > .3] = False
    course = DetourCourse()
    sensors = dict(imu_ready=True, vision_ready=True, yaw_deg=0.,
                   sonar_cm=145, sonar_state='range', obstacles=[],
                   ground_view=GroundView(x, y, floor))
    course.step(sensors, 0., 0., False)
    reason, steer, _ = course.step(sensors, .1, .1, False)
    assert 'clear side' in reason and steer == 0 and course.detours == 0


def test_rejoin_settles_near_original_line_with_steering_delay():
    sim = Sim([Box(0, 3)], wall_y=14, steer_lag_ticks=3).run()
    assert sim.result.startswith('Passed'), sim.result
    rejoin = [row for row in sim.trace if row[4] == 'Rejoining original line']
    assert abs(min(row[3] for row in rejoin)) <= 28
    handoff = next(row for row in sim.trace if row[0] > rejoin[-1][0])
    assert abs(handoff[1]) <= .15 and abs(handoff[3]) <= 4


def test_geometry_projects_masks_without_a_floor_colour(tmp_path):
    import json
    import numpy as np
    from paws_nav.ground_clearance import GroundCalibration

    corners = [(-1, .5), (1, .5), (1, 2), (-1, 2)]
    profile = tmp_path / 'camera.json'
    profile.write_text(json.dumps({
        'image_size': [64, 64],
        'ground_corners_m': corners,
        'corners_px': [[32 + 20*x, 55 - 20*y] for x, y in corners],
        'half_width_m': 1.6,
        'near_m': .25,
        'far_m': 2,
    }))
    ground = GroundCalibration(profile)
    probability = np.full((64, 64), .95)
    probability[:, 25:40] = .05
    probability[:, 45:51] = np.nan
    view = ground.estimate(probability)
    row = np.argmin(abs(view.y - 1.4))
    centre = np.argmin(abs(view.x))
    uncertain = np.argmin(abs(view.x - .8))
    assert view.blocked[row, centre] and not view.floor[row, centre]
    assert not view.floor[row, uncertain] and not view.blocked[row, uncertain]
    assert not view.floor[row, 0] and not view.blocked[row, 0]
    assert view.obstacle(140, .24)[1] == (-1,)


def test_adaptive_detour_prefers_smaller_clear_offset():
    course = DetourCourse()
    obstacle = Obstacle(-16, 5, .8, 'unclassified obstacle')
    assert course.start_swerve([obstacle], [obstacle], 190, 0, (-1, 1)) is None
    assert course.side == 1
    assert course.clearance_target == pytest.approx(.1625 + .15 + 1.9 * math.tan(math.radians(5)))
    other = DetourCourse()
    assert other.start_swerve([obstacle], [obstacle], 190, 0, (-1,)) is None
    assert other.side == -1 and other.clearance_target > course.clearance_target


def test_recent_floor_fills_blind_ground_but_never_overrides_current_blockage():
    import numpy as np
    from paws_nav.ground_clearance import GroundView

    x = np.linspace(-1., 1., 41)
    y = np.linspace(.25, 2.25, 41)
    known = np.broadcast_to((y >= 1.15)[:, None], (41, 41)).copy()
    blocked = np.zeros_like(known)
    row = np.argmin(abs(y - .95))
    blocked[row, 20] = True
    recent = GroundView(x, y, known, np.zeros_like(known))
    current = GroundView(x, y, known, blocked)
    merged = current.with_recent_floor((0., .5, 0.), [((0., 0., 0.), recent)])
    assert merged.floor[row, 19]
    assert not merged.floor[row, 20]
    assert not merged.floor[0].any()


def test_adaptive_approach_can_start_before_normal_sonar_trigger():
    import numpy as np
    from paws_nav.ground_clearance import GroundView

    x = np.linspace(-1.4, 1.4, 57)
    y = np.linspace(.25, 2.75, 51)
    floor = np.ones((len(y), len(x)), dtype=bool)
    floor[np.ix_((y >= 1.85) & (y <= 2.15), abs(x) <= .2)] = False
    floor[:, x < -.3] = False
    course = DetourCourse()
    sensors = dict(imu_ready=True, vision_ready=True, yaw_deg=0., sonar_cm=200,
                   sonar_state='range', obstacles=[], ground_view=GroundView(x, y, floor))
    assert course.step(dict(sensors, ground_frame_id=1), 0., 0., False)[1] == 0
    reason, steer, _ = course.step(dict(sensors, ground_frame_id=2), .1, .1, False)
    assert reason is None and steer > 0 and course.ground_detour


def test_sonar_associates_connected_mask_at_far_edge_of_range_band():
    import numpy as np
    from paws_nav.ground_clearance import GroundView

    x = np.linspace(-1.5, 1.5, 61)
    y = np.linspace(.25, 3.25, 61)
    patch = (y[:, None] >= 2.15) & (y[:, None] <= 2.3) & (abs(x[None, :]) <= .15)
    view = GroundView(x, y, ~patch, patch)
    obstacle, sides = view.obstacle(200, .37)
    assert obstacle is not None and sides == (-1, 1)
    assert view.obstacle(175, .37) == (None, ())

    isolated = patch & np.isclose(y[:, None], 2.15)
    assert GroundView(x, y, ~isolated, isolated).obstacle(200, .37) == (None, ())

    unknown_right = (x[None, :] >= .2) & (y[:, None] < 2.5)
    assert GroundView(x, y, ~patch & ~unknown_right, patch).obstacle(200, .37)[1] == (-1,)
