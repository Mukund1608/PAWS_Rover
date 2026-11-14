"""Grid-based A* path planning around static obstacles.

Pure Python/NumPy, no ROS/simulator dependency. Operates in local ENU
meters, same convention as lawnmower.py, so its output can sit alongside
a lawnmower path or feed straight into heading_controller for waypoint
following.
"""

import heapq
from dataclasses import dataclass

import numpy as np


@dataclass
class CircleObstacle:
    center: tuple  # (east_m, north_m)
    radius_m: float


@dataclass
class BoxObstacle:
    min_corner: tuple  # (east_m, north_m)
    max_corner: tuple  # (east_m, north_m)


def _inflated_circle_hit(cell_e, cell_n, obstacle: CircleObstacle, inflation_m):
    dx = cell_e - obstacle.center[0]
    dy = cell_n - obstacle.center[1]
    return (dx * dx + dy * dy) <= (obstacle.radius_m + inflation_m) ** 2


def _inflated_box_hit(cell_e, cell_n, obstacle: BoxObstacle, inflation_m):
    min_e, min_n = obstacle.min_corner
    max_e, max_n = obstacle.max_corner
    return (min_e - inflation_m <= cell_e <= max_e + inflation_m) and (
        min_n - inflation_m <= cell_n <= max_n + inflation_m
    )


def build_occupancy_grid(bounds, cell_size_m, obstacles, inflation_m=0.0):
    """Rasterize `obstacles` onto a grid over `bounds`.

    Args:
        bounds: ((e_min, n_min), (e_max, n_max)) in ENU meters.
        cell_size_m: grid cell edge length in meters. Must be > 0.
        obstacles: list of CircleObstacle / BoxObstacle.
        inflation_m: safety margin added to every obstacle's footprint
            (e.g. the rover's own radius), so planned paths keep that much
            clearance. Defaults to 0.0 (no margin) since rover footprint is
            rig-specific and not always known up front.

    Returns:
        (occupied, e_min, n_min) where `occupied` is a 2D bool ndarray
        indexed [row=north_index, col=east_index], True where blocked.
    """
    if cell_size_m <= 0:
        raise ValueError("cell_size_m must be positive")

    (e_min, n_min), (e_max, n_max) = bounds
    n_cols = int(np.ceil((e_max - e_min) / cell_size_m)) + 1
    n_rows = int(np.ceil((n_max - n_min) / cell_size_m)) + 1

    occupied = np.zeros((n_rows, n_cols), dtype=bool)
    for row in range(n_rows):
        cell_n = n_min + row * cell_size_m
        for col in range(n_cols):
            cell_e = e_min + col * cell_size_m
            for obstacle in obstacles:
                if isinstance(obstacle, CircleObstacle):
                    hit = _inflated_circle_hit(cell_e, cell_n, obstacle, inflation_m)
                elif isinstance(obstacle, BoxObstacle):
                    hit = _inflated_box_hit(cell_e, cell_n, obstacle, inflation_m)
                else:
                    raise TypeError(f"Unsupported obstacle type: {type(obstacle)!r}")
                if hit:
                    occupied[row, col] = True
                    break

    return occupied, e_min, n_min


_NEIGHBORS = [
    (-1, -1, np.sqrt(2)), (-1, 0, 1.0), (-1, 1, np.sqrt(2)),
    (0, -1, 1.0), (0, 1, 1.0),
    (1, -1, np.sqrt(2)), (1, 0, 1.0), (1, 1, np.sqrt(2)),
]


def _astar_grid(occupied, start_rc, goal_rc):
    n_rows, n_cols = occupied.shape

    def in_bounds(r, c):
        return 0 <= r < n_rows and 0 <= c < n_cols

    def heuristic(r, c):
        return np.hypot(goal_rc[0] - r, goal_rc[1] - c)

    open_heap = [(heuristic(*start_rc), 0.0, start_rc)]
    came_from = {}
    best_cost = {start_rc: 0.0}
    visited = set()

    while open_heap:
        _, cost, current = heapq.heappop(open_heap)
        if current in visited:
            continue
        visited.add(current)

        if current == goal_rc:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            return path[::-1]

        for dr, dc, step_cost in _NEIGHBORS:
            neighbor = (current[0] + dr, current[1] + dc)
            if not in_bounds(*neighbor) or occupied[neighbor]:
                continue
            new_cost = cost + step_cost
            if new_cost < best_cost.get(neighbor, np.inf):
                best_cost[neighbor] = new_cost
                came_from[neighbor] = current
                heapq.heappush(open_heap, (new_cost + heuristic(*neighbor), new_cost, neighbor))

    return None


def _simplify_path(points):
    """Drop collinear intermediate points, keeping only start, goal, and
    direction-change (turning) points -- same "sparse waypoints" philosophy
    as lawnmower.generate_lawnmower_path, and easier for heading_controller
    to steer between.
    """
    if len(points) <= 2:
        return points

    simplified = [points[0]]
    prev_dir = None
    for i in range(1, len(points) - 1):
        d1 = np.array(points[i]) - np.array(points[i - 1])
        d2 = np.array(points[i + 1]) - np.array(points[i])
        d1 = d1 / np.linalg.norm(d1)
        d2 = d2 / np.linalg.norm(d2)
        if not np.allclose(d1, d2):
            simplified.append(points[i])
    simplified.append(points[-1])
    return simplified


def plan_path(start_enu, goal_enu, bounds, cell_size_m, obstacles, inflation_m=0.0):
    """A* shortest path from `start_enu` to `goal_enu` around `obstacles`.

    Args:
        start_enu, goal_enu: (east_m, north_m) points. Must lie within
            `bounds` and outside every obstacle's inflated footprint.
        bounds, cell_size_m, obstacles, inflation_m: see
            `build_occupancy_grid`.

    Returns:
        (N, 2) ndarray of (east_m, north_m) waypoints from start to goal,
        simplified to direction-change points only (not one point per grid
        cell).

    Raises:
        ValueError: start/goal outside bounds, start/goal inside an
            inflated obstacle, or no path exists (goal unreachable within
            `bounds` given the obstacles).

    Locked-in decisions:
    - 8-connected grid (diagonal moves allowed) with Euclidean heuristic --
      admissible for this movement model, so the search is optimal *for the
      grid graph*. It approaches the true continuous-space shortest path as
      `cell_size_m` shrinks, but is not exactly it -- a coarse grid can
      produce a visibly "steppy" detour even though it's optimal on that
      grid. Shrink `cell_size_m` if a smoother path is needed, at the cost
      of more cells to search.
    """
    (e_min, n_min), (e_max, n_max) = bounds
    for label, point in (("start_enu", start_enu), ("goal_enu", goal_enu)):
        if not (e_min <= point[0] <= e_max and n_min <= point[1] <= n_max):
            raise ValueError(f"{label} {point} is outside bounds {bounds}")

    occupied, grid_e_min, grid_n_min = build_occupancy_grid(bounds, cell_size_m, obstacles, inflation_m)

    def to_rc(point):
        col = int(round((point[0] - grid_e_min) / cell_size_m))
        row = int(round((point[1] - grid_n_min) / cell_size_m))
        return row, col

    def to_enu(rc):
        row, col = rc
        return (grid_e_min + col * cell_size_m, grid_n_min + row * cell_size_m)

    start_rc = to_rc(start_enu)
    goal_rc = to_rc(goal_enu)

    if occupied[start_rc]:
        raise ValueError(f"start_enu {start_enu} is inside an (inflated) obstacle")
    if occupied[goal_rc]:
        raise ValueError(f"goal_enu {goal_enu} is inside an (inflated) obstacle")

    grid_path = _astar_grid(occupied, start_rc, goal_rc)
    if grid_path is None:
        raise ValueError("no path found: goal is unreachable from start given these obstacles/bounds")

    enu_path = [to_enu(rc) for rc in grid_path]
    enu_path[0] = tuple(start_enu)
    enu_path[-1] = tuple(goal_enu)
    return np.array(_simplify_path(enu_path))
