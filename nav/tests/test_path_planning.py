import numpy as np
import pytest

from paws_nav.path_planning import BoxObstacle, CircleObstacle, plan_path

BOUNDS = ((0.0, 0.0), (20.0, 20.0))
CELL_SIZE_M = 0.5


def test_straight_line_when_no_obstacles():
    path = plan_path((1.0, 1.0), (18.0, 1.0), BOUNDS, CELL_SIZE_M, obstacles=[])
    straight_line_dist = 17.0
    path_length = np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1))
    assert path_length == pytest.approx(straight_line_dist, abs=CELL_SIZE_M)
    # No obstacles -> no direction changes -> just start and goal.
    assert len(path) == 2


def test_path_detours_around_a_box_obstacle():
    obstacles = [BoxObstacle(min_corner=(8.0, 0.0), max_corner=(12.0, 15.0))]
    path = plan_path((2.0, 10.0), (18.0, 10.0), BOUNDS, CELL_SIZE_M, obstacles)

    straight_line_dist = 16.0
    path_length = np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1))
    assert path_length > straight_line_dist

    for e, n in path:
        assert not (8.0 <= e <= 12.0 and 0.0 <= n <= 15.0)


def test_path_detours_around_a_circle_obstacle():
    obstacles = [CircleObstacle(center=(10.0, 10.0), radius_m=3.0)]
    path = plan_path((2.0, 10.0), (18.0, 10.0), BOUNDS, CELL_SIZE_M, obstacles)

    for e, n in path:
        dist_to_center = np.hypot(e - 10.0, n - 10.0)
        assert dist_to_center >= 3.0 - CELL_SIZE_M


def test_inflation_gives_wider_berth():
    obstacles = [CircleObstacle(center=(10.0, 10.0), radius_m=3.0)]
    tight_path = plan_path((2.0, 10.0), (18.0, 10.0), BOUNDS, CELL_SIZE_M, obstacles, inflation_m=0.0)
    wide_path = plan_path((2.0, 10.0), (18.0, 10.0), BOUNDS, CELL_SIZE_M, obstacles, inflation_m=2.0)

    tight_closest = min(np.hypot(e - 10.0, n - 10.0) for e, n in tight_path)
    wide_closest = min(np.hypot(e - 10.0, n - 10.0) for e, n in wide_path)
    assert wide_closest > tight_closest


def test_raises_when_start_is_inside_an_obstacle():
    obstacles = [CircleObstacle(center=(5.0, 5.0), radius_m=2.0)]
    with pytest.raises(ValueError):
        plan_path((5.0, 5.0), (18.0, 18.0), BOUNDS, CELL_SIZE_M, obstacles)


def test_raises_when_goal_is_unreachable():
    # A box spanning the full width of the bounds walls off the goal entirely.
    obstacles = [BoxObstacle(min_corner=(9.0, -1.0), max_corner=(11.0, 21.0))]
    with pytest.raises(ValueError):
        plan_path((2.0, 10.0), (18.0, 10.0), BOUNDS, CELL_SIZE_M, obstacles)


def test_raises_when_start_outside_bounds():
    with pytest.raises(ValueError):
        plan_path((-5.0, 5.0), (10.0, 10.0), BOUNDS, CELL_SIZE_M, obstacles=[])


def test_path_endpoints_match_requested_start_and_goal_exactly():
    obstacles = [CircleObstacle(center=(10.0, 10.0), radius_m=3.0)]
    path = plan_path((2.3, 9.7), (17.6, 10.4), BOUNDS, CELL_SIZE_M, obstacles)
    assert path[0] == pytest.approx((2.3, 9.7))
    assert path[-1] == pytest.approx((17.6, 10.4))
