#!/usr/bin/env python3
"""Plot CG-IKSO baseline comparison figures from optimizer outputs."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt


METHOD_LABELS = {
    "fixed_seed": "Fixed seed",
    "nearest": "Nearest",
    "greedy": "Greedy",
    "proposed_dp": "Proposed DP",
}


def read_metrics(path: Path) -> list[dict[str, str]]:
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def read_sequence(path: Path) -> list[dict[str, str]]:
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def pair_q(row: dict[str, str]) -> list[float]:
    left = [float(row[f"left_q{i}_deg"]) for i in range(1, 8)]
    right = [float(row[f"right_q{i}_deg"]) for i in range(1, 8)]
    return left + right


def jump_curve(rows: list[dict[str, str]]) -> tuple[list[int], list[float]]:
    steps: list[int] = []
    jumps: list[float] = []
    for prev, cur in zip(rows, rows[1:]):
        dq = max(abs(a - b) for a, b in zip(pair_q(prev), pair_q(cur)))
        steps.append(int(cur["step"]))
        jumps.append(dq)
    return steps, jumps


def plot_metric_bars(metrics: list[dict[str, str]], out: Path) -> None:
    methods = [m["method"] for m in metrics]
    labels = [METHOD_LABELS.get(m, m) for m in methods]
    panels = [
        ("total_joint_motion_l1_deg", "Total joint motion (deg)", False),
        ("max_joint_jump_inf_deg", "Max joint jump (deg)", False),
        ("min_joint_margin_deg", "Min joint margin (deg)", True),
        ("mean_sync_error_deg", "Mean sync error (deg)", False),
    ]

    plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.25})
    fig, axes = plt.subplots(2, 2, figsize=(8.2, 5.8))
    axes = axes.ravel()
    colors = ["#6d7f8f", "#d08c60", "#88a65e", "#1f5f7a"]
    for ax, (key, ylabel, higher_better) in zip(axes, panels):
        values = [float(m[key]) for m in metrics]
        ax.bar(labels, values, color=colors)
        ax.set_ylabel(ylabel)
        ax.tick_params(axis="x", rotation=18)
        title_suffix = "higher is better" if higher_better else "lower is better"
        ax.set_title(title_suffix)
    fig.tight_layout()
    fig.savefig(out, dpi=300)
    plt.close(fig)


def plot_jump_curves(result_dir: Path, methods: list[str], out: Path) -> None:
    plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.25})
    fig, ax = plt.subplots(figsize=(7.0, 3.6))
    colors = {
        "fixed_seed": "#6d7f8f",
        "nearest": "#d08c60",
        "greedy": "#88a65e",
        "proposed_dp": "#1f5f7a",
    }
    for method in methods:
        seq_path = result_dir / f"{method}_selected_sequence.csv"
        if not seq_path.exists():
            continue
        rows = read_sequence(seq_path)
        steps, jumps = jump_curve(rows)
        ax.plot(
            steps,
            jumps,
            marker="o",
            markersize=3,
            label=METHOD_LABELS.get(method, method),
            color=colors.get(method),
        )
    ax.set_xlabel("Waypoint index")
    ax.set_ylabel("Max joint jump per step (deg)")
    ax.legend(loc="best")
    fig.tight_layout()
    fig.savefig(out, dpi=300)
    plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser(description="Plot CG-IKSO offline results.")
    parser.add_argument("--result-dir", required=True, type=Path)
    parser.add_argument("--out-dir", required=True, type=Path)
    args = parser.parse_args()

    metrics_path = args.result_dir / "metrics_summary.csv"
    metrics = read_metrics(metrics_path)
    args.out_dir.mkdir(parents=True, exist_ok=True)

    methods = [m["method"] for m in metrics]
    plot_metric_bars(metrics, args.out_dir / "cg_ikso_metric_comparison.png")
    plot_jump_curves(args.result_dir, methods, args.out_dir / "cg_ikso_joint_jump_curves.png")
    print(f"saved figures to {args.out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
