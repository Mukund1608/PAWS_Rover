"""Visual validation of the proportional heading controller.

Plot 1: left/right commands across the full heading-error range, for a few
kp values, to see saturation behavior and gain sensitivity.

Plot 2: a simple simulated closed loop (heading integrates toward target
proportional to right-left) showing heading error settling to zero, to
sanity-check stability before picking a kp for hardware tuning.

Run with:

    .venv/bin/python scripts/visualize_heading_controller.py
"""

import os
import sys

import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from paws_nav.heading_controller import compute_motor_commands, wrap_to_180

BASE_SPEED = 1.0
KP_VALUES = [0.5, 1.0, 2.0]


def plot_command_sweep(ax):
    errors = np.linspace(-180, 180, 361)
    for kp in KP_VALUES:
        left, right = compute_motor_commands(
            current_heading_deg=np.zeros_like(errors),
            target_bearing_deg=errors,
            base_speed=BASE_SPEED,
            kp=kp,
        )
        ax.plot(errors, right - left, label=f"kp={kp}")

    ax.set_xlabel("heading error (deg, target - current)")
    ax.set_ylabel("right - left command")
    ax.set_title("Turn response vs heading error")
    ax.axhline(0, color="k", linewidth=0.5)
    ax.axvline(0, color="k", linewidth=0.5)
    ax.grid(True, alpha=0.3)
    ax.legend()


def simulate_closed_loop(kp, sim_gain=40.0, dt=0.1, steps=100, start_error_deg=150.0):
    """Toy kinematic sim: heading turns toward target at a rate proportional
    to (right - left). Not the real rover model -- just enough to check the
    controller drives error to zero without oscillating out of control.
    """
    current = 0.0
    target = start_error_deg
    errors = []
    for _ in range(steps):
        left, right = compute_motor_commands(current, target, base_speed=BASE_SPEED, kp=kp)
        current = current + sim_gain * (right - left) * dt
        errors.append(wrap_to_180(target - current))
    return errors


def plot_convergence(ax):
    for kp in KP_VALUES:
        errors = simulate_closed_loop(kp)
        ax.plot(errors, label=f"kp={kp}")

    ax.set_xlabel("simulation step")
    ax.set_ylabel("heading error (deg)")
    ax.set_title("Simulated closed-loop convergence (toy kinematics)")
    ax.axhline(0, color="k", linewidth=0.5)
    ax.grid(True, alpha=0.3)
    ax.legend()


def main():
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5))
    plot_command_sweep(ax1)
    plot_convergence(ax2)
    fig.tight_layout()

    out_path = os.path.join(os.path.dirname(__file__), "heading_controller_preview.png")
    fig.savefig(out_path, dpi=150)
    print(f"Saved plot to {out_path}")


if __name__ == "__main__":
    main()
