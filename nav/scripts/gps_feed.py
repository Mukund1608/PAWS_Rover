"""GPS + heading input for the real rover, via the ESP32 hub.

GPS is wired to the ESP32 (not the Pi directly) -- see
esp32_firmware/PROTOCOL.md. This module reads the ESP32's relayed GPS
fixes over esp32_link.py's shared serial connection.

Heading: the rover's IMU (Adafruit BMI270) is accelerometer + gyroscope
only -- no magnetometer -- so there is no sensor that gives an absolute
compass heading directly. Until a magnetometer is added,
`read_compass_heading_deg()` computes heading from two consecutive GPS
fixes instead (course over ground -- the direction the rover actually
travelled between them). This only works once the rover has moved a
noticeable distance between fixes; it returns None otherwise, and
callers must handle that (see heading_bridge.py).
"""

import time

import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))

from paws_nav.bearing import bearing_deg, haversine_distance

import esp32_link

# Below this much movement between fixes, don't trust the
# course-over-ground bearing -- GPS jitter at a near-standstill would
# otherwise produce a wildly unstable "heading".
MIN_MOVEMENT_FOR_HEADING_M = 1.0

_last_fix_for_heading = None  # (lat, lon) of the last fix used, to diff against


def read_gps_fix():
    """Return (latitude_deg, longitude_deg) from the most recent fix
    relayed by the ESP32, or None if no fix has arrived yet.

    Callers must handle None -- there is no fake/placeholder fallback
    anymore now that this reads the real link; None genuinely means
    "no GPS fix yet" (cold start, no satellite lock, or the ESP32
    link isn't up).
    """
    return esp32_link.get_link().latest_gps()


def read_compass_heading_deg():
    """Return the rover's current heading in degrees (0=N, 90=E),
    computed from the last two sufficiently-different GPS fixes
    (course over ground), or None if not enough movement/history exists
    yet to compute one.

    This is a stand-in for a real compass/magnetometer, which this
    rover doesn't have (see module docstring). It only reflects the
    rover's actual heading while it is moving in a straight-ish line;
    it says nothing while stationary or turning in place.
    """
    global _last_fix_for_heading

    current_fix = read_gps_fix()
    if current_fix is None:
        _last_fix_for_heading=None
        return None

    if _last_fix_for_heading is None:
        _last_fix_for_heading = current_fix
        return None

    distance_m = haversine_distance(*_last_fix_for_heading, *current_fix)
    if distance_m < MIN_MOVEMENT_FOR_HEADING_M:
        return None  # not moved enough since the last heading fix to trust a bearing

    heading = bearing_deg(*_last_fix_for_heading, *current_fix)
    _last_fix_for_heading = current_fix
    return heading


if __name__ == "__main__":
    print("Reading live GPS + course-over-ground heading from the ESP32 (Ctrl+C to stop)...")
    while True:
        fix = read_gps_fix()
        heading = read_compass_heading_deg()
        if fix is None:
            print("Waiting for GPS fix...")
        else:
            lat, lon = fix
            heading_str = f"{heading:.1f} deg" if heading is not None else "unknown (not enough movement yet)"
            print(f"lat={lat:.6f}  lon={lon:.6f}  heading={heading_str}")
        time.sleep(1.0)
