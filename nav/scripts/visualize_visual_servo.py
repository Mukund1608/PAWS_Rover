"""Visual validation of the visual servoing (final approach) module.

Plot 1: target bearing correction vs. horizontal pixel offset, for a few
camera FOVs, to see the linear pixel-to-angle mapping and its slope.

Plot 2: a toy "approach" simulation -- bbox area ratio growing as the rover
closes distance -- showing where is_target_reached flips true for a given
reached_area_ratio threshold.

Run with:

    .venv/bin/python scripts/visualize_visual_servo.py
"""

import os
import sys

import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from paws_nav.visual_servo import Detection, compute_target_bearing, is_target_reached

IMAGE_WIDTH_PX = 640.0
IMAGE_HEIGHT_PX = 480.0
FOV_VALUES = [40.0, 60.0, 90.0]
REACHED_AREA_RATIO = 0.25


def plot_bearing_correction(ax):
    offsets = np.linspace(-IMAGE_WIDTH_PX / 2, IMAGE_WIDTH_PX / 2, 201)
    for fov in FOV_VALUES:
        corrections = [
            compute_target_bearing(
                current_heading_deg=0.0,
                detection=Detection(
                    offset_x_px=offset,
                    bbox_width_px=50.0,
                    bbox_height_px=50.0,
                    image_width_px=IMAGE_WIDTH_PX,
                    image_height_px=IMAGE_HEIGHT_PX,
                ),
                camera_fov_deg=fov,
            )
            for offset in offsets
        ]
        ax.plot(offsets, corrections, label=f"fov={fov} deg")

    ax.set_xlabel("pixel offset from center (px)")
    ax.set_ylabel("target bearing correction (deg)")
    ax.set_title("Pixel offset -> heading correction")
    ax.axhline(0, color="k", linewidth=0.5)
    ax.axvline(0, color="k", linewidth=0.5)
    ax.grid(True, alpha=0.3)
    ax.legend()


def simulate_approach(steps=60, start_bbox_frac=0.02, growth_rate=1.08):
    """Toy sim: bbox width/height grow geometrically each step as the rover
    closes in, starting small and eventually filling the frame. Not a real
    distance model -- just enough to see when is_target_reached flips.
    """
    bbox_w = IMAGE_WIDTH_PX * np.sqrt(start_bbox_frac)
    bbox_h = IMAGE_HEIGHT_PX * np.sqrt(start_bbox_frac)
    ratios = []
    reached_flags = []
    for _ in range(steps):
        detection = Detection(
            offset_x_px=0.0,
            bbox_width_px=bbox_w,
            bbox_height_px=bbox_h,
            image_width_px=IMAGE_WIDTH_PX,
            image_height_px=IMAGE_HEIGHT_PX,
        )
        ratio = (bbox_w * bbox_h) / (IMAGE_WIDTH_PX * IMAGE_HEIGHT_PX)
        ratios.append(ratio)
        reached_flags.append(is_target_reached(detection, REACHED_AREA_RATIO))
        bbox_w = min(bbox_w * growth_rate, IMAGE_WIDTH_PX)
        bbox_h = min(bbox_h * growth_rate, IMAGE_HEIGHT_PX)
    return ratios, reached_flags


def plot_reached_threshold(ax):
    ratios, reached_flags = simulate_approach()
    steps = np.arange(len(ratios))
    ax.plot(steps, ratios, label="bbox area ratio")
    ax.axhline(REACHED_AREA_RATIO, color="r", linestyle="--", label=f"reached_area_ratio={REACHED_AREA_RATIO}")

    reached_step = next((i for i, r in enumerate(reached_flags) if r), None)
    if reached_step is not None:
        ax.axvline(reached_step, color="g", linestyle=":", label=f"TARGET_REACHED @ step {reached_step}")

    ax.set_xlabel("simulation step (toy approach)")
    ax.set_ylabel("bbox area / image area")
    ax.set_title("Simulated approach: when TARGET_REACHED fires")
    ax.grid(True, alpha=0.3)
    ax.legend()


def main():
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5))
    plot_bearing_correction(ax1)
    plot_reached_threshold(ax2)
    fig.tight_layout()

    out_path = os.path.join(os.path.dirname(__file__), "visual_servo_preview.png")
    fig.savefig(out_path, dpi=150)
    print(f"Saved plot to {out_path}")


if __name__ == "__main__":
    main()
