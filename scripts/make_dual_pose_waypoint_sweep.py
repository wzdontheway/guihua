#!/usr/bin/env python3
"""Generate conservative dual-arm 6D waypoint sweeps for IK-only validation."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path


START = {
    "left": [600.0, 360.0, 220.0, -3.089233, 0.0, 0.872665],
    "right": [600.0, -360.0, 220.0, -3.089233, 0.0, 2.181662],
}


CASES = {
    # Already validated direction, extended moderately.
    "extend_yz_20wp": {
        "steps": 20,
        "left_delta": [0.0, -35.0, -45.0, -0.020, 0.0, 0.0],
        "right_delta": [0.0, 52.5, -45.0, -0.020, 0.0, 0.0],
    },
    # Same length with a small yaw change, useful for 6D pose paper framing.
    "extend_yz_yaw_20wp": {
        "steps": 20,
        "left_delta": [0.0, -30.0, -35.0, -0.018, 0.0, 0.035],
        "right_delta": [0.0, 45.0, -35.0, -0.018, 0.0, -0.035],
    },
    # Slight x motion, still conservative.
    "extend_xyz_25wp": {
        "steps": 25,
        "left_delta": [25.0, -35.0, -35.0, -0.018, 0.0, 0.020],
        "right_delta": [25.0, 50.0, -35.0, -0.018, 0.0, -0.020],
    },
    # Longer but not lower than z=170, intended as the next likely candidate.
    "longer_pose_30wp": {
        "steps": 30,
        "left_delta": [35.0, -45.0, -50.0, -0.025, 0.0, 0.045],
        "right_delta": [35.0, 65.0, -50.0, -0.025, 0.0, -0.045],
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
            left = interpolate(START["left"], left_delta, s)
            right = interpolate(START["right"], right_delta, s)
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
    parser = argparse.ArgumentParser(description="Generate dual-arm 6D waypoint sweep cases.")
    parser.add_argument("--out-dir", type=Path, default=Path("examples/cg_ikso_sweeps"))
    parser.add_argument("--case", choices=sorted(CASES), default=None)
    args = parser.parse_args()

    names = [args.case] if args.case else sorted(CASES)
    for name in names:
        path = write_case(args.out_dir, name, CASES[name])
        print(path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
