import numpy as np
import pytest

from paws_nav.gps_utils import EARTH_RADIUS_M, enu_to_latlon, latlon_to_enu

ORIGIN_LAT = 42.3736
ORIGIN_LON = -72.5199


def test_origin_maps_to_zero():
    east, north = latlon_to_enu(ORIGIN_LAT, ORIGIN_LON, ORIGIN_LAT, ORIGIN_LON)
    assert east == pytest.approx(0.0, abs=1e-6)
    assert north == pytest.approx(0.0, abs=1e-6)


def test_one_degree_latitude_matches_spherical_arc_length():
    east, north = latlon_to_enu(ORIGIN_LAT + 1.0, ORIGIN_LON, ORIGIN_LAT, ORIGIN_LON)
    expected_north = np.radians(1.0) * EARTH_RADIUS_M  # ~111.3km for R=6378137m
    assert north == pytest.approx(expected_north, rel=1e-9)
    assert east == pytest.approx(0.0, abs=1e-6)


def test_moving_east_increases_east_only():
    east, north = latlon_to_enu(ORIGIN_LAT, ORIGIN_LON + 0.001, ORIGIN_LAT, ORIGIN_LON)
    assert east > 0
    assert north == pytest.approx(0.0, abs=1e-6)


def test_round_trip_scalar():
    lat, lon = ORIGIN_LAT + 0.0007, ORIGIN_LON - 0.0009
    east, north = latlon_to_enu(lat, lon, ORIGIN_LAT, ORIGIN_LON)
    lat2, lon2 = enu_to_latlon(east, north, ORIGIN_LAT, ORIGIN_LON)
    assert lat2 == pytest.approx(lat, abs=1e-9)
    assert lon2 == pytest.approx(lon, abs=1e-9)


def test_round_trip_array():
    lats = np.array([ORIGIN_LAT, ORIGIN_LAT + 0.001, ORIGIN_LAT - 0.0005])
    lons = np.array([ORIGIN_LON, ORIGIN_LON - 0.001, ORIGIN_LON + 0.0007])
    east, north = latlon_to_enu(lats, lons, ORIGIN_LAT, ORIGIN_LON)
    lat2, lon2 = enu_to_latlon(east, north, ORIGIN_LAT, ORIGIN_LON)
    np.testing.assert_allclose(lat2, lats, atol=1e-9)
    np.testing.assert_allclose(lon2, lons, atol=1e-9)
