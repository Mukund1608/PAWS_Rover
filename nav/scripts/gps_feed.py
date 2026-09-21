"""GPS + compass sensor input for the real rover -- PLACEHOLDER.

Provides the two live readings the navigation stack needs to compute a
steering command on real hardware: the rover's current GPS fix (for
`paws_nav.bearing`/`gps_utils`) and its current compass heading (for
`paws_nav.heading_controller`, which needs a heading, not a position).

Both functions below are stubs. Replace their internals once the exact
hardware is wired up -- nothing else in the navigation stack needs to
change when you do, since everything downstream (bearing.py,
gps_utils.py, heading_controller.py) already just takes plain
lat/lon/degree numbers, sim-derived or real.

Planned real hardware, per the PDR:
    - GPS: NEO-6M module, NMEA sentences over UART/serial. Parse with
      `pynmea2` (a GGA or RMC sentence gives lat/lon directly).
    - Compass heading: not yet decided -- likely an IMU (e.g. a
      magnetometer/accelerometer combo breakout) read over I2C. Could
      also be derived from consecutive GPS fixes (course-over-ground)
      if no separate compass is used, at the cost of needing the rover
      to already be moving to get a heading.
"""

import time


def read_gps_fix():
    """Return (latitude_deg, longitude_deg) from the real GPS module.

    PLACEHOLDER: returns a fixed, fake coordinate so the rest of the
    pipeline (bearing/heading/motor loop) can be exercised end-to-end
    on the Pi before the real GPS module is wired in.

    TODO once the NEO-6M is connected:
        import serial, pynmea2
        ser = serial.Serial("/dev/ttyS0", baudrate=9600, timeout=1)
        line = ser.readline().decode("ascii", errors="replace").strip()
        if line.startswith("$GPGGA") or line.startswith("$GPRMC"):
            msg = pynmea2.parse(line)
            return msg.latitude, msg.longitude
    """
    # Fake fix -- swap for a real NEO-6M read above.
    return (42.3868, -72.5301)  # placeholder: UMass Amherst area


def read_compass_heading_deg():
    """Return the rover's current compass heading in degrees (0=N, 90=E).

    PLACEHOLDER: returns a fixed heading. heading_controller needs this
    -- it's the rover's own orientation, not a bearing to anywhere.

    TODO once a compass/IMU is wired in:
        - I2C magnetometer: read raw mag_x/mag_y, atan2, apply hard/soft
          iron calibration, convert to compass degrees.
        - Or, if no dedicated compass: derive heading from the last two
          GPS fixes via `paws_nav.bearing.bearing_deg()` (course over
          ground) -- only valid while actually moving.
    """
    return 0.0  # placeholder: "facing north"


def stream_gps_fixes(poll_hz=1.0):
    """Yield (lat, lon, heading_deg) forever, polling at `poll_hz`.

    Convenience generator for scripts (e.g. heading_bridge.py) that want
    a continuous feed rather than calling both functions separately
    every loop iteration.
    """
    period_s = 1.0 / poll_hz
    while True:
        lat, lon = read_gps_fix()
        heading = read_compass_heading_deg()
        yield lat, lon, heading
        time.sleep(period_s)


if __name__ == "__main__":
    print("Streaming placeholder GPS + compass fixes (Ctrl+C to stop)...")
    for lat, lon, heading in stream_gps_fixes(poll_hz=1.0):
        print(f"lat={lat:.6f}  lon={lon:.6f}  heading={heading:.1f} deg")
