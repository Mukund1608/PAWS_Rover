"""Boustrophedon (lawnmower) search pattern generator.

Operates purely in local ENU meters on an axis-aligned rectangular search
area. The caller supplies the search boundary in local coordinates.
"""

import numpy as np


def generate_lawnmower_path(boundary_enu, swath_width_m, start_corner=None):
    """Generate a full-coverage boustrophedon path over a rectangular area.

    Args:
        boundary_enu: 4 (east_m, north_m) points defining the search area.
            Treated as an axis-aligned bounding rectangle (min/max of the
            given points), regardless of point order.
        swath_width_m: row spacing (perpendicular distance between sweep
            lines), in meters. Must be > 0.
        start_corner: optional (east_m, north_m) bbox corner to start from.
            Defaults to the bbox corner closest to the ENU origin (0, 0),
            i.e. closest to the rover start position.

    Returns:
        (N, 2) numpy array of (east_m, north_m) waypoints tracing the
        zigzag path. Each row of the sweep contributes exactly 2 waypoints
        (its two ends); consumers can interpolate between them as needed.
    """
    if swath_width_m <= 0:
        raise ValueError("swath_width_m must be positive")

    corners = np.asarray(boundary_enu, dtype=float)
    if corners.shape != (4, 2):
        raise ValueError("boundary_enu must contain 4 (east, north) points")

    e_min, n_min = corners.min(axis=0)
    e_max, n_max = corners.max(axis=0)

    if start_corner is None:
        bbox_corners = [(e_min, n_min), (e_min, n_max), (e_max, n_min), (e_max, n_max)]
        start_corner = min(bbox_corners, key=lambda c: c[0] ** 2 + c[1] ** 2)
    start_e, start_n = start_corner

    sweep_along_east = (e_max - e_min) >= (n_max - n_min)

    if sweep_along_east:
        cross_positions = _row_positions(n_min, n_max, swath_width_m)
        if _closer_to_hi(start_n, n_min, n_max):
            cross_positions = cross_positions[::-1]
        along_lo, along_hi = e_min, e_max
        start_from_lo = not _closer_to_hi(start_e, e_min, e_max)
    else:
        cross_positions = _row_positions(e_min, e_max, swath_width_m)
        if _closer_to_hi(start_e, e_min, e_max):
            cross_positions = cross_positions[::-1]
        along_lo, along_hi = n_min, n_max
        start_from_lo = not _closer_to_hi(start_n, n_min, n_max)

    waypoints = []
    forward = start_from_lo
    for cross in cross_positions:
        a, b = (along_lo, along_hi) if forward else (along_hi, along_lo)
        if sweep_along_east:
            waypoints.append((a, cross))
            waypoints.append((b, cross))
        else:
            waypoints.append((cross, a))
            waypoints.append((cross, b))
        forward = not forward

    return np.array(waypoints)


def _row_positions(lo, hi, spacing):
    """Sweep-line positions from lo to hi inclusive, spaced by `spacing`.

    Always includes both lo and hi so the pattern covers the full boundary
    edge, even when spacing doesn't evenly divide (hi - lo).
    """
    if hi - lo < 1e-9:
        return np.array([lo])

    n_steps = int(np.ceil((hi - lo) / spacing))
    positions = lo + np.arange(n_steps + 1) * spacing
    positions = positions[positions <= hi]
    if positions[-1] < hi - 1e-9:
        positions = np.append(positions, hi)
    return positions


def _closer_to_hi(value, lo, hi):
    return abs(value - hi) < abs(value - lo)
