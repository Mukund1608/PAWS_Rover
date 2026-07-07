import numpy as np
import pytest

from paws_nav.bearing import bearing_deg, haversine_distance
from paws_nav.gps_utils import EARTH_RADIUS_M

ORIGIN_LAT = 42.3736
ORIGIN_LON = -72.5199

# Small offset (~11m) used for cardinal-direction bearing checks. At this
# scale the ellipsoid/sphere distinction is irrelevant.
SMALL_DEG = 0.0001


def test_distance_zero_for_same_point():
    d = haversine_distance(ORIGIN_LAT, ORIGIN_LON, ORIGIN_LAT, ORIGIN_LON)
    assert d == pytest.approx(0.0, abs=1e-9)


def test_distance_one_degree_latitude():
    d = haversine_distance(ORIGIN_LAT, ORIGIN_LON, ORIGIN_LAT + 1.0, ORIGIN_LON)
    expected = np.radians(1.0) * EARTH_RADIUS_M
    assert d == pytest.approx(expected, rel=1e-9)


def test_distance_is_symmetric():
    lat2, lon2 = ORIGIN_LAT + 0.01, ORIGIN_LON - 0.02
    d_ab = haversine_distance(ORIGIN_LAT, ORIGIN_LON, lat2, lon2)
    d_ba = haversine_distance(lat2, lon2, ORIGIN_LAT, ORIGIN_LON)
    assert d_ab == pytest.approx(d_ba)


def test_bearing_due_north():
    b = bearing_deg(ORIGIN_LAT, ORIGIN_LON, ORIGIN_LAT + SMALL_DEG, ORIGIN_LON)
    assert b == pytest.approx(0.0, abs=1e-6)


def test_bearing_due_east():
    b = bearing_deg(ORIGIN_LAT, ORIGIN_LON, ORIGIN_LAT, ORIGIN_LON + SMALL_DEG)
    assert b == pytest.approx(90.0, abs=1e-2)


def test_bearing_due_south():
    b = bearing_deg(ORIGIN_LAT, ORIGIN_LON, ORIGIN_LAT - SMALL_DEG, ORIGIN_LON)
    assert b == pytest.approx(180.0, abs=1e-6)


def test_bearing_due_west():
    b = bearing_deg(ORIGIN_LAT, ORIGIN_LON, ORIGIN_LAT, ORIGIN_LON - SMALL_DEG)
    assert b == pytest.approx(270.0, abs=1e-2)


def test_bearing_is_always_in_0_360_range():
    lats2 = np.array([ORIGIN_LAT + 0.001, ORIGIN_LAT - 0.001, ORIGIN_LAT, ORIGIN_LAT])
    lons2 = np.array([ORIGIN_LON, ORIGIN_LON, ORIGIN_LON + 0.001, ORIGIN_LON - 0.001])
    b = bearing_deg(ORIGIN_LAT, ORIGIN_LON, lats2, lons2)
    assert np.all(b >= 0.0)
    assert np.all(b < 360.0)


def test_bearing_supports_array_broadcasting():
    lats2 = np.array([ORIGIN_LAT + SMALL_DEG, ORIGIN_LAT - SMALL_DEG])
    lons2 = np.array([ORIGIN_LON, ORIGIN_LON])
    b = bearing_deg(ORIGIN_LAT, ORIGIN_LON, lats2, lons2)
    np.testing.assert_allclose(b, [0.0, 180.0], atol=1e-6)


def test_reverse_bearing_is_roughly_180_apart_for_short_hops():
    lat2, lon2 = ORIGIN_LAT + SMALL_DEG, ORIGIN_LON + SMALL_DEG
    b_forward = bearing_deg(ORIGIN_LAT, ORIGIN_LON, lat2, lon2)
    b_reverse = bearing_deg(lat2, lon2, ORIGIN_LAT, ORIGIN_LON)
    assert (b_reverse - b_forward) % 360 == pytest.approx(180.0, abs=0.1)
