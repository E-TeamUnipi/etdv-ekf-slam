import csv
import math
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def error_stats(values):
    if not values:
        return 0.0, 0.0

    rmse = math.sqrt(sum(value * value for value in values) / len(values))
    max_abs = max(abs(value) for value in values)
    return rmse, max_abs

def add_stats_box(axis, values, unit):
    rmse, max_abs = error_stats(values)

    axis.text(
        0.99,
        0.95,
        f"RMSE: {rmse:.4f} {unit}\nmax |error|: {max_abs:.4f} {unit}",
        transform=axis.transAxes,
        ha="right",
        va="top",
        fontsize=9,
        bbox={
            "boxstyle": "round,pad=0.35",
            "facecolor": "white",
            "alpha": 0.8,
            "edgecolor": "0.7",
        },
    )


def main():
    if len(sys.argv) != 3:
        raise SystemExit("usage: plot_pid_errors.py <input.csv> <output.png>")

    csv_path = sys.argv[1]
    png_path = sys.argv[2]

    times = []
    d_errors = []
    theta_errors = []

    with open(csv_path, newline="") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            times.append(float(row["time"]))
            d_errors.append(float(row["d"]))
            theta_errors.append(float(row["theta_e"]))

    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(12, 8))

    axes[0].plot(times, d_errors, linewidth=1.2)
    axes[0].axhline(0.0, color="black", linewidth=0.8, alpha=0.5)
    axes[0].set_ylabel("d [m]")
    axes[0].set_title("Lateral Error")
    axes[0].grid(True, alpha=0.3)
    add_stats_box(axes[0], d_errors, "m")

    axes[1].plot(times, theta_errors, linewidth=1.2, color="tab:orange")
    axes[1].axhline(0.0, color="black", linewidth=0.8, alpha=0.5)
    axes[1].set_xlabel("time [s]")
    axes[1].set_ylabel("theta_e [rad]")
    axes[1].set_title("Heading Error")
    axes[1].grid(True, alpha=0.3)
    add_stats_box(axes[1], theta_errors, "rad")

    fig.tight_layout()
    fig.savefig(png_path, dpi=150)


if __name__ == "__main__":
    main()