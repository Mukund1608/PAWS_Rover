"""Real-hardware navigation loop: GPS -> bearing -> Ackermann controller
-> ESP32 (throttle + steering). Run this ON THE ROVER (Raspberry Pi 5),
not in the sim.

    gps_feed.read_gps_fix() / read_compass_heading_deg()  [real, reads the ESP32 link]
        -> paws_nav.bearing.bearing_deg()                  [real, tested]
        -> paws_nav.heading_controller.compute_ackermann_command()  [real, tested]
        -> motor_driver.send_motor_command()               [real, writes to the ESP32 link]

Usage:
    python scripts/heading_bridge.py --target-lat 42.3875 --target-lon -72.5290

Before trusting this on the actual rover, read
esp32_firmware/PROTOCOL.md's "Known unverified assumptions" section --
the ESC neutral point and steering sign both need a bench check first.
"""

import argparse
import sys
import time

from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # so `paws_nav` resolves when run from scripts/

from paws_nav.bearing import bearing_deg, haversine_distance
from paws_nav.heading_controller import compute_ackermann_command

import gps_feed
import motor_driver

ARRIVAL_RADIUS_M = 2.0  # consumer GPS accuracy is often +/-3-5m -- don't set this tighter than that
LOOP_HZ = 10.0
BASE_THROTTLE = 0.1  # conservative for a first bench/yard test -- raise once behavior is confirmed correct
BOOTSTRAP_THROTTLE = 0.05  # slower still -- used only while driving blind, see run()'s comment below
KP = 1.0
MAX_STEERING_DEG = 30.0  # must match motor_driver.MAX_STEERING_DEG and the ESP32 firmware


def run(target_lat, target_lon):
    print(f"Navigating toward ({target_lat}, {target_lon}).")
    print("Waiting for a GPS fix...")

    period_s = 1.0 / LOOP_HZ
    bootstrap_at=None
    try:
        while True:
            fix = gps_feed.read_gps_fix()

            if fix is None:
                # No fix at all yet -- genuinely nothing to do but wait.
                motor_driver.send_motor_command(0.0, 0.0)
                print("Waiting (no GPS fix yet)...")
                time.sleep(period_s)
                continue

            heading_deg = gps_feed.read_compass_heading_deg()
            if heading_deg is None:
                # Have a fix, but not enough movement yet to compute a
                # course-over-ground heading (see gps_feed.py -- there's
                # no magnetometer on this rover). Heading can ONLY
                # become known by actually moving, so sitting still
                # here would deadlock forever: no movement -> no
                # heading -> no throttle -> no movement. Drive straight
                # and slow instead, purely to rack up enough distance
                # for a heading estimate -- steering corrections start
                # as soon as one exists, next loop iteration onward.
                if bootstrap_at is None:bootstrap_at=time.monotonic()
                if time.monotonic()-bootstrap_at>5:raise RuntimeError('No heading after 5 seconds; use GPS-free Auto dashboard')
                motor_driver.send_motor_command(BOOTSTRAP_THROTTLE, 0.0)
                print("Bootstrapping heading -- driving straight until enough movement to compute one...")
                time.sleep(period_s)
                continue

            bootstrap_at=None
            lat, lon = fix
            distance_m = haversine_distance(lat, lon, target_lat, target_lon)
            if distance_m <= ARRIVAL_RADIUS_M:
                print(f"Arrived (within {ARRIVAL_RADIUS_M} m). Stopping.")
                motor_driver.stop()
                return

            target_bearing = bearing_deg(lat, lon, target_lat, target_lon)
            throttle, steering_deg = compute_ackermann_command(
                current_heading_deg=heading_deg,
                target_bearing_deg=target_bearing,
                base_throttle=BASE_THROTTLE,
                kp=KP,
                max_steering_deg=MAX_STEERING_DEG,
            )
            motor_driver.send_motor_command(throttle, steering_deg)

            print(
                f"pos=({lat:.6f},{lon:.6f})  heading={heading_deg:.1f} deg  "
                f"target_bearing={target_bearing:.1f} deg  dist={distance_m:.2f} m"
            )
            time.sleep(period_s)
    except KeyboardInterrupt:
        print("\nInterrupted -- stopping motors.")
    finally:
        motor_driver.stop()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--target-lat", type=float, required=True)
    parser.add_argument("--target-lon", type=float, required=True)
    args = parser.parse_args()
    run(args.target_lat, args.target_lon)
