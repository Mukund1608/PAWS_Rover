"""Exercise the measured planner through its production course entry point."""
import math

import numpy as np
import pytest

from paws_nav.auto_search import AutoSearch
from paws_nav.detour import DetourCourse, DetourSettings
from paws_nav.ground_clearance import GroundView
from paws_nav.local_planner import Chassis


@pytest.mark.parametrize('mirror, search_mode', [(1, False), (-1, False), (1, True)])
def test_bin_wall_and_return_to_segment(mirror, search_mode):
    body = Chassis(.46, .09, .34, .7, .75)
    course = DetourCourse(DetourSettings(chassis=body, route_m=7., speed_mps=.54))
    axis = np.arange(-2., 2.01, .05)
    ahead = np.arange(.30, 3.51, .05)
    u, v = np.meshgrid(axis, ahead)
    x = y = yaw = steer = 0.
    offsets = []
    search = AutoSearch(clock=lambda: tick*.1, chassis=body, speed_mps=.54)
    rejoined = False
    for tick in range(200):
        if tick:
            radius = body.right_radius_m if steer >= 0 else body.left_radius_m
            yaw += .054 * steer / (30.*radius)
            x += .054*math.sin(yaw)
            y += .054*math.cos(yaw)
        c, s = math.cos(yaw), math.sin(yaw)
        world_x = x + c*u + s*(v+body.sonar_ahead_of_rear_axle_m)
        world_y = y - s*u + c*(v+body.sonar_ahead_of_rear_axle_m)
        bin_mask = (abs(world_x)<.19) & (world_y>4.) & (world_y<4.55)
        wall = world_x*mirror < -.62
        visible = (v>=.95) & (abs(u)<v*.9)
        ground = GroundView(axis, ahead, visible & ~(bin_mask|wall), visible & (bin_mask|wall))
        echo = (4.-y)/c-body.sonar_ahead_of_rear_axle_m
        valid = 0 < echo <= 4 and abs(x+(echo+body.sonar_ahead_of_rear_axle_m)*s)<.19
        sensors = dict(imu_ready=True, vision_ready=True, yaw_deg=math.degrees(yaw),
                       ground_view=ground, ground_frame_id=tick, sonar_cm=echo*100 if valid else None,
                       sonar_state='range' if valid else 'no_echo')
        if search_mode:
            sensors['connected'] = True
            if tick == 0:
                search.start(8., sensors, demo_route=True)
            _, steer = search.step(sensors)
            rejoined |= search.rejoined
            result = search.reason if not search.active else None
        else:
            result, steer, _ = course.step(sensors, tick*.1, .1, tick>0)
        offsets.append(mirror*x)
        if result:
            break
    if search_mode:
        assert result and result.startswith('Search route complete') and rejoined, result
    else:
        assert result and result.startswith('Passed'), (result, course.snapshot(), course.events)
    assert max(offsets) > .325 and min(offsets) > -.15
    assert abs(x)<.15 and abs(math.degrees(yaw))<5


def test_unknown_floor_blocks_even_a_recognized_obstacle():
    from paws_nav.obstacle_avoidance import Obstacle
    course = DetourCourse(DetourSettings(chassis=Chassis(.5,.1,.3,.8,.8)))
    axis = np.linspace(-2,2,81)
    unknown = np.zeros((81,81), dtype=bool)
    sensors = dict(imu_ready=True, vision_ready=True, yaw_deg=0., ground_frame_id=1,
                   ground_view=GroundView(axis,axis,unknown,unknown),
                   sonar_cm=140., obstacles=[Obstacle(-8,8,.9,'chair')])
    course.step(sensors, 0., 0., False)
    result, steering, _ = course.step(sensors, .1, .1, False)
    assert 'no observed clear curve' in result and steering == 0.


def test_body_credit_is_local_and_approach_floor_expires():
    planner = DetourCourse(DetourSettings(chassis=Chassis(.5,.1,.3,.8,.8))).planner
    axis = np.linspace(-1.,1.,41)
    forward = np.linspace(.3,2.,35)
    floor = np.ones((len(forward),len(axis)), dtype=bool)
    planner.observe(GroundView(axis,forward,floor), (0.,-1.,0.), 0.)
    pose = (0.,0.,90.)
    def cell(x, y):
        return tuple((np.rint(np.array([y,x])/planner.cell).astype(int)
                      - planner.origin[::-1] + planner.size//2))
    side = cell(0.,.25)
    assert planner.clearance_grid(pose,1.)[side]
    stale = planner.clearance_grid(pose,8.)
    assert not stale[side] and stale[cell(.25,0.)]
    assert not planner.clearance_grid((0.,0.,0.),8.)[cell(.25,0.)]
    planner.block_at[cell(.25,0.)] = 8.
    assert not planner.clearance_grid(pose,8.)[cell(.25,0.)]

