#!/usr/bin/env python3
"""Generate dual-arm 6D waypoints from the earlier box-moving task points."""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path


KEYPOINTS = [
    {
        "name": "position_start",
        "left": [800.0, 250.0, 1200.0, math.pi / 6.0, math.pi / 3.0, 0.0],
        "right": [800.0, -250.0, 1200.0, math.pi / 6.0, math.pi / 3.0, 5.0 * math.pi / 12.0],
    },
    {
        "name": "position_target",
        "left": [750.0, 350.0, 400.0, -math.pi, 0.0, math.pi / 4.0],
        "right": [750.0, -350.0, 400.0, -math.pi, 0.0, 3.0 * math.pi / 4.0],
    },
    {
        "name": "position_closer",
        "left": [750.0, 275.0, 85.0, -math.pi, 0.0, math.pi / 4.0],
        "right": [750.0, -275.0, 85.0, -math.pi, 0.0, 3.0 * math.pi / 4.0],
    },
]


def interp(a: list[float], b: list[float], s: float) -> list[float]:
    return [(1.0 - s) * x + s * y for x, y in zip(a, b)]


def write_segment(path: Path, start_idx: int, end_idx: int, steps: int) -> None:
    start = KEYPOINTS[start_idx]
    end = KEYPOINTS[end_idx]
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(
            [
                "step",
                "s",
                "left_x",
                "left_y",
                "left_z",
                "left_rx",
                "left_ry",
                "left_rz",
                "right_x",
                "right_y",
                "right_z",
                "right_rx",
                "right_ry",
                "right_rz",
            ]
        )
        for i in range(steps):
            s = i / (steps - 1) if steps > 1 else 0.0
            left = interp(start["left"], end["left"], s)
            right = interp(start["right"], end["right"], s)
            writer.writerow(
                [
                    i + 1,
                    f"{s:.6f}",
                    *[f"{v:.6f}" for v in left],
                    *[f"{v:.6f}" for v in right],
                ]
            )


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate box-task dual-arm waypoint CSVs.")
    parser.add_argument("--out-dir", type=Path, default=Path("examples/box_task_waypoints"))
    parser.add_argument("--steps-approach", type=int, default=40)
    parser.add_argument("--steps-insert", type=int, default=30)
    args = parser.parse_args()

    write_segment(args.out_dir / "box_task_start_to_target_40wp.csv", 0, 1, args.steps_approach)
    write_segment(args.out_dir / "box_task_target_to_closer_30wp.csv", 1, 2, args.steps_insert)
    print(args.out_dir / "box_task_start_to_target_40wp.csv")
    print(args.out_dir / "box_task_target_to_closer_30wp.csv")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
