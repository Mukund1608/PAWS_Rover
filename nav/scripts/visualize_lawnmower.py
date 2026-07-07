"""Visual validation of the lawnmower path generator.

Takes 4 GPS boundary corners, converts them to local ENU meters, generates
a boustrophedon path, and plots the boundary + path in ENU space. Run with:

    .venv/bin/python scripts/visualize_lawnmower.py
"""

import os
import sys

import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from paws_nav.gps_utils import latlon_to_enu
from paws_nav.lawnmower import generate_lawnmower_path

# Example search field near the UMass Amherst campus (placeholder coords).
GPS_ORIGIN = (42.3736, -72.5199)
GPS_CORNERS = [
    (42.3736, -72.5199),
    (42.3736, -72.5175),
    (42.3754, -72.5175),
    (42.3754, -72.5199),
]

SWATH_WIDTH_M = 6.0


def main():
    origin_lat, origin_lon = GPS_ORIGIN
    lats = [c[0] for c in GPS_CORNERS]
    lons = [c[1] for c in GPS_CORNERS]
    east, north = latlon_to_enu(lats, lons, origin_lat, origin_lon)
    boundary_enu = list(zip(east.tolist(), north.tolist()))

    path = generate_lawnmower_path(boundary_enu, swath_width_m=SWATH_WIDTH_M)

    boundary_plot = boundary_enu + [boundary_enu[0]]
    bx, by = zip(*boundary_plot)

    fig, ax = plt.subplots(figsize=(8, 6))
    ax.plot(bx, by, "k--", label="search boundary")
    ax.plot(path[:, 0], path[:, 1], "b.-", label="lawnmower path")
    ax.plot(path[0, 0], path[0, 1], "go", markersize=10, label="start")
    ax.plot(path[-1, 0], path[-1, 1], "rs", markersize=10, label="end")
    ax.plot(0, 0, "k*", markersize=12, label="GPS origin")

    ax.set_xlabel("East (m)")
    ax.set_ylabel("North (m)")
    ax.set_title(f"Boustrophedon search pattern (swath = {SWATH_WIDTH_M} m)")
    ax.set_aspect("equal")
    ax.legend()
    ax.grid(True, alpha=0.3)

    out_path = os.path.join(os.path.dirname(__file__), "lawnmower_preview.png")
    fig.savefig(out_path, dpi=150)
    print(f"Saved plot to {out_path}")
    print(f"Boundary (ENU): {boundary_enu}")
    print(f"Generated {len(path)} waypoints ({len(path) // 2} rows)")


if __name__ == "__main__":
    main()
