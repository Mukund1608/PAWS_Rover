"""Real-hardware navigation loop: GPS -> bearing -> heading controller ->
motor driver. Run this ON THE ROVER (Raspberry Pi 5), not in the sim.

This is the actual "does the navigation pipeline work on hardware" test
-- it ties together every piece that currently only has a placeholder:
    gps_feed.read_gps_fix() / read_compass_heading_deg()   [placeholder]
        -> paws_nav.bearing.bearing_deg()                  [real, tested]
        -> paws_nav.heading_controller.compute_motor_commands()  [real, tested]
        -> motor_driver.send_motor_command()               [placeholder]

Nothing in the middle two steps needs to change once the placeholders
are replaced with real sensor/motor code -- that's the whole point of
keeping paws_nav pure and hardware-agnostic.

Usage:
    python scripts/heading_bridge.py --target-lat 42.3875 --target-lon -72.5290
"""

import argparse
import sys
import time

sys.path.insert(0, "..")  # so `paws_nav` resolves when run from scripts/

from paws_nav.bearing import bearing_deg, haversine_distance
from paws_nav.heading_controller import compute_motor_commands

import gps_feed
import motor_driver

ARRIVAL_RADIUS_M = 1.0  # stop once within this distance of the target
LOOP_HZ = 2.0
BASE_SPEED = 0.6
KP = 1.0


def run(target_lat, target_lon):
    print(f"Navigating toward ({target_lat}, {target_lon}) -- placeholder GPS/compass/motor I/O.")
    print("Replace gps_feed.py and motor_driver.py's internals once hardware is wired up; nothing here needs to change.")

    period_s = 1.0 / LOOP_HZ
    try:
        while True:
            lat, lon = gps_feed.read_gps_fix()
            heading_deg = gps_feed.read_compass_heading_deg()

            distance_m = haversine_distance(lat, lon, target_lat, target_lon)
            if distance_m <= ARRIVAL_RADIUS_M:
                print(f"Arrived (within {ARRIVAL_RADIUS_M} m). Stopping.")
                motor_driver.stop()
                return

            target_bearing = bearing_deg(lat, lon, target_lat, target_lon)
            left_cmd, right_cmd = compute_motor_commands(
                current_heading_deg=heading_deg,
                target_bearing_deg=target_bearing,
                base_speed=BASE_SPEED,
                kp=KP,
            )
            motor_driver.send_motor_command(left_cmd, right_cmd)

            print(
                f"pos=({lat:.6f},{lon:.6f})  heading={heading_deg:.1f} deg  "
                f"target_bearing={target_bearing:.1f} deg  dist={distance_m:.2f} m"
            )
            time.sleep(period_s)
    except KeyboardInterrupt:
        print("\nInterrupted -- stopping motors.")
        motor_driver.stop()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--target-lat", type=float, required=True)
    parser.add_argument("--target-lon", type=float, required=True)
    args = parser.parse_args()
    run(args.target_lat, args.target_lon)
