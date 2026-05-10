#!/usr/bin/env python3
"""Generate dual-arm 6D waypoint sweeps from the current measured TCP pose."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path


# Measured on 2026-05-09 using debug_edg_feedback. RPY is converted to rad.
LEFT_START = [315.000, 285.413, 981.662, -2.62677, 0.53514, -2.28569]
RIGHT_START = [318.508, -287.821, 981.375, -2.62642, 0.47322, -2.22739]


CASES = {
    # Safe baseline: modest translation and orientation change.
    "near_pose_20wp": {
        "steps": 20,
        "left_delta": [25.0, -35.0, -30.0, 0.030, -0.020, 0.040],
        "right_delta": [25.0, 35.0, -30.0, 0.030, 0.020, -0.040],
    },
    # More vertical and yaw change, intended to reveal seed branch differences.
    "pose_yaw_z_30wp": {
        "steps": 30,
        "left_delta": [35.0, -45.0, -45.0, 0.040, -0.030, 0.090],
        "right_delta": [35.0, 45.0, -45.0, 0.040, 0.030, -0.090],
    },
    # Asymmetric motion to make sync cost meaningful.
    "asym_sync_30wp": {
        "steps": 30,
        "left_delta": [55.0, -20.0, -35.0, 0.025, -0.020, 0.060],
        "right_delta": [15.0, 55.0, -35.0, 0.025, 0.020, -0.060],
    },
    # Longer, still conservative around the current high-Z pose.
    "long_pose_40wp": {
        "steps": 40,
        "left_delta": [60.0, -60.0, -60.0, 0.050, -0.040, 0.110],
        "right_delta": [60.0, 60.0, -60.0, 0.050, 0.040, -0.110],
    },
}


def interpolate(start: list[float], delta: list[float], s: float) -> list[float]:
    return [a + s * b for a, b in zip(start, delta)]


def write_case(out_dir: Path, name: str, spec: dict[str, object]) -> Path:
    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / f"{name}.csv"
    steps = int(spec["steps"])
    left_delta = list(spec["left_delta"])
    right_delta = list(spec["right_delta"])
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
            left = interpolate(LEFT_START, left_delta, s)
            right = interpolate(RIGHT_START, right_delta, s)
            writer.writerow(
                [
                    i + 1,
                    f"{s:.6f}",
                    *[f"{v:.6f}" for v in left],
                    *[f"{v:.6f}" for v in right],
                ]
            )
    return path


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate sweeps from current TCP pose.")
    parser.add_argument("--out-dir", type=Path, default=Path("examples/current_pose_sweeps"))
    parser.add_argument("--case", choices=sorted(CASES), default=None)
    args = parser.parse_args()

    names = [args.case] if args.case else sorted(CASES)
    for name in names:
        print(write_case(args.out_dir, name, CASES[name]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
