"""Visual validation of haversine distance + bearing.

Plots a rover position and several target points, with an arrow for each
showing the computed bearing, annotated with bearing (deg) and distance (m).
Run with:

    .venv/bin/python scripts/visualize_bearing.py
"""

import os
import sys

import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from paws_nav.bearing import bearing_deg, haversine_distance
from paws_nav.gps_utils import latlon_to_enu

ROVER = (42.3736, -72.5199)
TARGETS = [
    (42.3745, -72.5199),  # due north
    (42.3736, -72.5185),  # due east
    (42.3727, -72.5199),  # due south
    (42.3736, -72.5213),  # due west
    (42.3745, -72.5185),  # northeast-ish
]


def main():
    rover_lat, rover_lon = ROVER
    fig, ax = plt.subplots(figsize=(7, 7))

    rover_e, rover_n = 0.0, 0.0
    ax.plot(rover_e, rover_n, "k*", markersize=16, label="rover")

    for lat, lon in TARGETS:
        east, north = latlon_to_enu(lat, lon, rover_lat, rover_lon)
        bearing = bearing_deg(rover_lat, rover_lon, lat, lon)
        dist = haversine_distance(rover_lat, rover_lon, lat, lon)

        ax.plot([rover_e, east], [rover_n, north], "b-o")
        ax.annotate(
            f"{bearing:.1f} deg\n{dist:.1f} m",
            xy=(east, north),
            xytext=(5, 5),
            textcoords="offset points",
        )

    ax.set_xlabel("East (m)")
    ax.set_ylabel("North (m)")
    ax.set_title("Haversine bearing/distance from rover to targets")
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.legend()

    out_path = os.path.join(os.path.dirname(__file__), "bearing_preview.png")
    fig.savefig(out_path, dpi=150)
    print(f"Saved plot to {out_path}")
    for lat, lon in TARGETS:
        b = bearing_deg(rover_lat, rover_lon, lat, lon)
        d = haversine_distance(rover_lat, rover_lon, lat, lon)
        print(f"target ({lat:.4f}, {lon:.4f}): bearing={b:.2f} deg, distance={d:.2f} m")


if __name__ == "__main__":
    main()
