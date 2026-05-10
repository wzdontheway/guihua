#!/usr/bin/env python3
"""Plot QP path metrics against SDK IK baseline metrics."""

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
    parser.add_argument("qp_csv")
    parser.add_argument("sdk_csv")
    parser.add_argument("--out-dir", default="figures")
    parser.add_argument("--prefix", default="qp_sdk_comparison")
    args = parser.parse_args()

    qp_rows = load_rows(args.qp_csv)
    sdk_rows = load_rows(args.sdk_csv)
    if len(qp_rows) != len(sdk_rows):
        raise SystemExit("QP and SDK CSV files must have the same row count")

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    step = col(qp_rows, "step")
    qp_margin = col(qp_rows, "min_margin_deg")
    sdk_margin = col(sdk_rows, "sdk_min_margin_deg")
    qp_step = col(qp_rows, "max_delta_deg")
    sdk_step = col(sdk_rows, "sdk_max_delta_from_prev_deg")
    sdk_qp_diff = col(sdk_rows, "sdk_max_delta_from_qp_deg")

    plt.rcParams.update(
        {
            "font.size": 10,
            "axes.grid": True,
            "grid.alpha": 0.28,
            "lines.linewidth": 1.8,
        }
    )

    fig, axes = plt.subplots(3, 1, figsize=(6.5, 6.6), sharex=True)
    axes[0].plot(step, qp_margin, label="QP path", color="#1f77b4")
    axes[0].plot(step, sdk_margin, "--", label="SDK baseline", color="#d62728")
    axes[0].set_ylabel("Joint margin (deg)")
    axes[0].set_ylim(bottom=0)
    axes[0].legend(loc="best")

    axes[1].plot(step, qp_step, label="QP path", color="#1f77b4")
    axes[1].plot(step, sdk_step, "--", label="SDK baseline", color="#d62728")
    axes[1].set_ylabel("Joint step (deg)")
    axes[1].set_ylim(bottom=0)

    axes[2].plot(step, sdk_qp_diff, color="#111111")
    axes[2].set_ylabel("Max |SDK-QP| (deg)")
    axes[2].set_xlabel("Waypoint index")
    axes[2].set_ylim(bottom=0)

    fig.tight_layout()
    fig.savefig(out_dir / f"{args.prefix}_qp_sdk_comparison.png", dpi=300)
    plt.close(fig)

    print(f"saved figure to {out_dir / f'{args.prefix}_qp_sdk_comparison.png'}")


if __name__ == "__main__":
    main()
