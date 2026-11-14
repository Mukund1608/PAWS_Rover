"""Haversine great-circle distance and initial compass bearing between GPS points.

Operates directly on raw lat/lon (degrees) — this is for nodes that need a
real-time GPS fix (e.g. the heading/bearing controller), not for path
planning/gridding, which stays in local ENU meters (see gps_utils).
"""

import numpy as np

from paws_nav.gps_utils import EARTH_RADIUS_M


def haversine_distance(lat1, lon1, lat2, lon2):
    """Great-circle distance in meters between two lat/lon points (degrees).

    Inputs may be scalars or array-like (broadcasts elementwise).
    """
    phi1 = np.radians(lat1)
    phi2 = np.radians(lat2)
    d_phi = np.radians(np.asarray(lat2, dtype=float) - np.asarray(lat1, dtype=float))
    d_lambda = np.radians(np.asarray(lon2, dtype=float) - np.asarray(lon1, dtype=float))

    a = np.sin(d_phi / 2) ** 2 + np.cos(phi1) * np.cos(phi2) * np.sin(d_lambda / 2) ** 2
    c = 2 * np.arctan2(np.sqrt(a), np.sqrt(1 - a))
    return EARTH_RADIUS_M * c


def bearing_deg(lat1, lon1, lat2, lon2):
    """Initial compass bearing in degrees [0, 360) from point 1 to point 2.

    0 = due north, 90 = due east, 180 = due south, 270 = due west.
    Inputs may be scalars or array-like (broadcasts elementwise).
    """
    phi1 = np.radians(lat1)
    phi2 = np.radians(lat2)
    d_lambda = np.radians(np.asarray(lon2, dtype=float) - np.asarray(lon1, dtype=float))

    y = np.sin(d_lambda) * np.cos(phi2)
    x = np.cos(phi1) * np.sin(phi2) - np.sin(phi1) * np.cos(phi2) * np.cos(d_lambda)
    theta = np.arctan2(y, x)
    return (np.degrees(theta) + 360.0) % 360.0
