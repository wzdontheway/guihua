#!/usr/bin/env python3
"""Plot Cartesian path IK against joint-space interpolation baseline."""

import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def load_rows(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def col(rows, name):
    return [float(r[name]) for r in rows]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("baseline_csv")
    parser.add_argument("--out-dir", default="figures")
    parser.add_argument("--prefix", default="joint_interp_baseline")
    args = parser.parse_args()

    rows = load_rows(args.baseline_csv)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    step = col(rows, "step")
    target_x = col(rows, "target_x")
    target_y = col(rows, "target_y")
    target_z = col(rows, "target_z")
    interp_x = col(rows, "interp_x")
    interp_y = col(rows, "interp_y")
    interp_z = col(rows, "interp_z")
    qp_error = col(rows, "qp_error_mm")
    interp_error = col(rows, "joint_interp_error_mm")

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
    ax.plot(target_x, target_y, target_z, label="Desired Cartesian path", color="#1f77b4")
    ax.plot(interp_x, interp_y, interp_z, "--", label="Joint-space interpolation", color="#d62728")
    ax.scatter([target_x[0]], [target_y[0]], [target_z[0]], s=38, color="#2ca02c", label="Start")
    ax.scatter([target_x[-1]], [target_y[-1]], [target_z[-1]], s=38, color="#111111", label="Target")
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Y (mm)")
    ax.set_zlabel("Z (mm)")
    ax.legend(loc="best")
    fig.tight_layout()
    fig.savefig(out_dir / f"{args.prefix}_cartesian_deviation_3d.png", dpi=300)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(6.4, 3.4))
    ax.plot(step, qp_error, label="Proposed Cartesian path IK", color="#1f77b4")
    ax.plot(step, interp_error, "--", label="Joint-space interpolation", color="#d62728")
    ax.set_xlabel("Waypoint index")
    ax.set_ylabel("Cartesian deviation (mm)")
    ax.set_ylim(bottom=0)
    ax.legend(loc="best")
    fig.tight_layout()
    fig.savefig(out_dir / f"{args.prefix}_cartesian_deviation_error.png", dpi=300)
    plt.close(fig)

    print(f"saved figures to {out_dir}")


if __name__ == "__main__":
    main()
