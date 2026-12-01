import pytest

from paws_nav.obstacle_avoidance import AvoidanceParams, Obstacle, ObstacleAvoider, bbox_to_obstacle


class FakeClock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def make_avoider(**overrides):
    clock = FakeClock()
    return ObstacleAvoider(AvoidanceParams(**overrides), clock=clock), clock


def test_bbox_centred_straddles_zero_bearing():
    obs = bbox_to_obstacle(600, 300, 680, 500, image_w=1280, image_h=720, hfov_deg=66.0)
    assert obs.left_deg < 0.0 < obs.right_deg
    assert obs.left_deg == pytest.approx(-obs.right_deg)


def test_bbox_spanning_full_width_matches_fov_edges():
    obs = bbox_to_obstacle(0, 0, 1280, 720, image_w=1280, image_h=720, hfov_deg=66.0)
    assert obs.left_deg == pytest.approx(-33.0, abs=0.01)
    assert obs.right_deg == pytest.approx(33.0, abs=0.01)


def test_bbox_on_right_side_has_positive_bearing():
    obs = bbox_to_obstacle(900, 300, 1000, 500, image_w=1280, image_h=720, hfov_deg=66.0)
    assert 0.0 < obs.left_deg < obs.right_deg


def test_closeness_is_bottom_edge_fraction_and_clamped():
    assert bbox_to_obstacle(0, 0, 100, 360, 1280, 720, 66.0).closeness == pytest.approx(0.5)
    assert bbox_to_obstacle(0, 0, 100, 900, 1280, 720, 66.0).closeness == 1.0


def test_no_obstacles_drives_straight_at_cruise_throttle():
    avoider, _ = make_avoider()
    cmd = avoider.update([])
    assert cmd.state == "CLEAR"
    assert cmd.steering_deg == 0.0
    assert cmd.throttle == pytest.approx(avoider.params.cruise_throttle)


def test_far_obstacle_is_ignored():
    avoider, _ = make_avoider()
    cmd = avoider.update([Obstacle(-5, 5, 0.30)])
    assert cmd.state == "CLEAR"


def test_obstacle_left_of_centre_steers_right_and_slows():
    avoider, _ = make_avoider()
    cmd = avoider.update([Obstacle(-12, -2, 0.70)])
    assert cmd.state == "AVOIDING"
    assert cmd.steering_deg > 0.0
    assert cmd.throttle < avoider.params.cruise_throttle


def test_obstacle_right_of_centre_steers_left():
    avoider, _ = make_avoider()
    cmd = avoider.update([Obstacle(2, 12, 0.70)])
    assert cmd.state == "AVOIDING"
    assert cmd.steering_deg < 0.0


def test_obstacle_beside_the_path_is_not_avoided():
    avoider, _ = make_avoider()
    cmd = avoider.update([Obstacle(20, 30, 0.70)])
    assert cmd.state == "CLEAR"
    assert cmd.steering_deg == 0.0


def test_close_obstacle_in_path_stops():
    avoider, _ = make_avoider()
    cmd = avoider.update([Obstacle(-5, 5, 0.90)])
    assert cmd.state == "STOP"
    assert cmd.throttle == 0.0


def test_close_obstacle_beside_path_does_not_stop():
    avoider, _ = make_avoider()
    cmd = avoider.update([Obstacle(25, 32, 0.95)])
    assert cmd.state == "CLEAR"


def test_no_gap_in_view_stops():
    avoider, _ = make_avoider()
    cmd = avoider.update([Obstacle(-40, 40, 0.70)])
    assert cmd.state == "STOP"
    assert cmd.throttle == 0.0


def test_steering_never_exceeds_max():
    avoider, _ = make_avoider()
    cmd = avoider.update([Obstacle(-18, -1, 0.70)])
    assert cmd.state == "AVOIDING"
    assert abs(cmd.steering_deg) <= avoider.params.max_steering_deg


def test_swerve_continues_briefly_after_obstacle_leaves_view():
    avoider, clock = make_avoider(hold_s=0.8)
    swerve = avoider.update([Obstacle(-12, -2, 0.70)])
    clock.t += 0.3
    held = avoider.update([])
    assert held.state == "AVOIDING"
    assert held.steering_deg == pytest.approx(swerve.steering_deg)
    clock.t += 1.0
    assert avoider.update([]).state == "CLEAR"


def test_centred_obstacle_does_not_flip_flop():
    avoider, clock = make_avoider()
    signs = []
    for _ in range(5):
        cmd = avoider.update([Obstacle(-3, 3, 0.70)])
        signs.append(cmd.steering_deg > 0)
        clock.t += 0.1
    assert len(set(signs)) == 1


def test_stays_committed_until_clear_by_the_exit_margin():
    # Obstacle just outside the straight path: free for a fresh avoider...
    fresh, _ = make_avoider()
    assert fresh.update([Obstacle(-30, -12, 0.70)]).state == "CLEAR"

    # ...but an avoider that was just swerving keeps swerving until the
    # obstacle is clear by the extra exit margin.
    committed, _ = make_avoider()
    assert committed.update([Obstacle(-12, -2, 0.70)]).state == "AVOIDING"
    assert committed.update([Obstacle(-30, -12, 0.70)]).state == "AVOIDING"
