"""GPS <-> local ENU (East-North-Up) conversion, equirectangular approximation.

Accurate to ~cm at search-field scale (up to a few km from the origin).
All downstream planning (grids, A*, VFH) operates in ENU meters, never raw lat/lon.
"""

import numpy as np

EARTH_RADIUS_M = 6378137.0  # WGS84 equatorial radius


def latlon_to_enu(lat, lon, origin_lat, origin_lon):
    """Convert lat/lon (degrees) to local ENU (east_m, north_m) relative to an origin.

    lat/lon may be scalars or array-like (broadcasts elementwise).
    """
    lat = np.asarray(lat, dtype=float)
    lon = np.asarray(lon, dtype=float)
    origin_lat_rad = np.radians(origin_lat)

    d_lat = np.radians(lat - origin_lat)
    d_lon = np.radians(lon - origin_lon)

    north = d_lat * EARTH_RADIUS_M
    east = d_lon * EARTH_RADIUS_M * np.cos(origin_lat_rad)
    return east, north


def enu_to_latlon(east, north, origin_lat, origin_lon):
    """Convert local ENU (east_m, north_m) back to lat/lon (degrees).

    east/north may be scalars or array-like (broadcasts elementwise).
    """
    east = np.asarray(east, dtype=float)
    north = np.asarray(north, dtype=float)
    origin_lat_rad = np.radians(origin_lat)

    d_lat = north / EARTH_RADIUS_M
    d_lon = east / (EARTH_RADIUS_M * np.cos(origin_lat_rad))

    lat = origin_lat + np.degrees(d_lat)
    lon = origin_lon + np.degrees(d_lon)
    return lat, lon
