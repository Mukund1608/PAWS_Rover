import numpy as np
import pytest

from paws_nav.lawnmower import generate_lawnmower_path

# Wide rectangle: east dimension (20m) > north dimension (10m)
WIDE_RECT = [(0.0, 0.0), (20.0, 0.0), (20.0, 10.0), (0.0, 10.0)]
# Tall rectangle: north dimension (20m) > east dimension (10m)
TALL_RECT = [(0.0, 0.0), (10.0, 0.0), (10.0, 20.0), (0.0, 20.0)]


def test_rejects_non_positive_swath_width():
    with pytest.raises(ValueError):
        generate_lawnmower_path(WIDE_RECT, 0.0)
    with pytest.raises(ValueError):
        generate_lawnmower_path(WIDE_RECT, -1.0)


def test_rejects_malformed_boundary():
    with pytest.raises(ValueError):
        generate_lawnmower_path([(0.0, 0.0), (1.0, 1.0)], 1.0)


def test_wide_rectangle_sweeps_along_east():
    path = generate_lawnmower_path(WIDE_RECT, swath_width_m=5.0)
    # Each row is a pair of waypoints with equal north (cross-axis fixed).
    for i in range(0, len(path), 2):
        assert path[i][1] == pytest.approx(path[i + 1][1])
        assert path[i][0] != pytest.approx(path[i + 1][0])


def test_tall_rectangle_sweeps_along_north():
    path = generate_lawnmower_path(TALL_RECT, swath_width_m=5.0)
    # Each row is a pair of waypoints with equal east (cross-axis fixed).
    for i in range(0, len(path), 2):
        assert path[i][0] == pytest.approx(path[i + 1][0])
        assert path[i][1] != pytest.approx(path[i + 1][1])


def test_row_spacing_matches_swath_width():
    path = generate_lawnmower_path(WIDE_RECT, swath_width_m=5.0)
    cross_values = path[::2, 1]  # north value of each row
    spacings = np.abs(np.diff(cross_values))
    assert np.allclose(spacings, 5.0)


def test_full_coverage_reaches_both_edges():
    # 10m north span, 3m swath does not divide evenly -> last row must
    # still snap to the far edge so no strip is left uncovered.
    path = generate_lawnmower_path(WIDE_RECT, swath_width_m=3.0)
    cross_values = path[::2, 1]
    assert cross_values.min() == pytest.approx(0.0)
    assert cross_values.max() == pytest.approx(10.0)


def test_default_start_corner_is_closest_to_origin():
    # Rectangle offset away from the ENU origin; nearest corner is (5, 5).
    rect = [(5.0, 5.0), (25.0, 5.0), (25.0, 15.0), (5.0, 15.0)]
    path = generate_lawnmower_path(rect, swath_width_m=5.0)
    assert tuple(path[0]) == pytest.approx((5.0, 5.0))


def test_explicit_start_corner_is_honored():
    path = generate_lawnmower_path(WIDE_RECT, swath_width_m=5.0, start_corner=(20.0, 10.0))
    assert tuple(path[0]) == pytest.approx((20.0, 10.0))


def test_zigzag_alternates_direction_each_row():
    path = generate_lawnmower_path(WIDE_RECT, swath_width_m=5.0)
    row_start_e = path[::2, 0]
    # Consecutive rows must start from opposite ends (boustrophedon, not
    # a repeated raster that would require a long transit every row).
    diffs = np.diff(row_start_e)
    assert np.all(np.abs(diffs) > 0)
    signs = np.sign(diffs)
    assert np.all(signs[:-1] != signs[1:]) or len(signs) <= 1


def test_consecutive_rows_connect_without_jumps():
    path = generate_lawnmower_path(WIDE_RECT, swath_width_m=5.0)
    # End of row i and start of row i+1 must share the same "along" value
    # (that's the turn at the end of a sweep leg).
    for i in range(1, len(path) - 1, 2):
        assert path[i][0] == pytest.approx(path[i + 1][0])


def test_narrow_field_smaller_than_swath_still_covers_both_edges():
    path = generate_lawnmower_path(WIDE_RECT, swath_width_m=50.0)
    cross_values = path[::2, 1]
    assert cross_values.min() == pytest.approx(0.0)
    assert cross_values.max() == pytest.approx(10.0)


def test_boundary_point_order_does_not_matter():
    shuffled = [(20.0, 10.0), (0.0, 0.0), (0.0, 10.0), (20.0, 0.0)]
    path = generate_lawnmower_path(shuffled, swath_width_m=5.0)
    assert path[:, 0].min() == pytest.approx(0.0)
    assert path[:, 0].max() == pytest.approx(20.0)
    assert path[:, 1].min() == pytest.approx(0.0)
    assert path[:, 1].max() == pytest.approx(10.0)
