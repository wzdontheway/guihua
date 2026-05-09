#!/usr/bin/env python3
"""Plot path IK CSV metrics for paper figures."""

import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def load_rows(csv_path):
    with open(csv_path, newline="") as f:
        reader = csv.DictReader(f)
        return list(reader)


def col(rows, name):
    return [float(r[name]) for r in rows]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("csv_path")
    parser.add_argument("--out-dir", default="build/figures")
    parser.add_argument("--prefix", default=None)
    args = parser.parse_args()

    rows = load_rows(args.csv_path)
    if not rows:
        raise SystemExit(f"empty CSV: {args.csv_path}")

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    prefix = args.prefix or Path(args.csv_path).stem

    step = col(rows, "step")
    target_x = col(rows, "target_x")
    target_y = col(rows, "target_y")
    target_z = col(rows, "target_z")
    actual_x = col(rows, "actual_x")
    actual_y = col(rows, "actual_y")
    actual_z = col(rows, "actual_z")
    error_mm = col(rows, "error_mm")
    min_margin_deg = col(rows, "min_margin_deg")
    max_delta_deg = col(rows, "max_delta_deg")

    plt.rcParams.update(
        {
            "font.size": 10,
            "axes.grid": True,
            "grid.alpha": 0.28,
            "lines.linewidth": 1.8,
        }
    )

    fig = plt.figure(figsize=(6.3, 5.1))
    ax = fig.add_subplot(111, projection="3d")
    ax.plot(target_x, target_y, target_z, label="Cartesian waypoints", color="#1f77b4")
    ax.plot(actual_x, actual_y, actual_z, "--", label="IK FK verification", color="#d62728")
    ax.scatter([target_x[0]], [target_y[0]], [target_z[0]], s=38, color="#2ca02c", label="Start")
    ax.scatter([target_x[-1]], [target_y[-1]], [target_z[-1]], s=38, color="#111111", label="Target")
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Y (mm)")
    ax.set_zlabel("Z (mm)")
    ax.legend(loc="best")
    fig.tight_layout()
    fig.savefig(out_dir / f"{prefix}_3d_path.png", dpi=300)
    plt.close(fig)

    fig, axes = plt.subplots(3, 1, figsize=(6.4, 6.4), sharex=True)
    axes[0].plot(step, error_mm, color="#1f77b4")
    axes[0].set_ylabel("Position error (mm)")
    axes[0].set_ylim(bottom=0)

    axes[1].plot(step, min_margin_deg, color="#2ca02c")
    axes[1].set_ylabel("Joint margin (deg)")
    axes[1].set_ylim(bottom=0)

    axes[2].plot(step, max_delta_deg, color="#d62728")
    axes[2].set_ylabel("Joint step (deg)")
    axes[2].set_xlabel("Waypoint index")
    axes[2].set_ylim(bottom=0)

    fig.tight_layout()
    fig.savefig(out_dir / f"{prefix}_metrics.png", dpi=300)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(6.2, 3.1))
    ax.plot(step, error_mm, color="#1f77b4")
    ax.set_xlabel("Waypoint index")
    ax.set_ylabel("Position error (mm)")
    ax.set_ylim(bottom=0)
    fig.tight_layout()
    fig.savefig(out_dir / f"{prefix}_error.png", dpi=300)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(6.2, 3.1))
    ax.plot(step, min_margin_deg, color="#2ca02c")
    ax.set_xlabel("Waypoint index")
    ax.set_ylabel("Joint-limit margin (deg)")
    ax.set_ylim(bottom=0)
    fig.tight_layout()
    fig.savefig(out_dir / f"{prefix}_margin.png", dpi=300)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(6.2, 3.1))
    ax.plot(step, max_delta_deg, color="#d62728")
    ax.set_xlabel("Waypoint index")
    ax.set_ylabel("Max joint step (deg)")
    ax.set_ylim(bottom=0)
    fig.tight_layout()
    fig.savefig(out_dir / f"{prefix}_joint_step.png", dpi=300)
    plt.close(fig)

    print(f"saved figures to {out_dir}")


if __name__ == "__main__":
    main()
