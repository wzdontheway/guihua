#!/usr/bin/env python3
"""Generate small local 6D sweeps from the latest current robot TCP pose."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path


# Latest measured SDK FK pose, 2026-05-09.
LEFT_START = [746.465215, 475.169800, 1041.756750, -1.400394, 0.648689, -1.333374]
RIGHT_START = [761.479915, -363.105708, 1111.938654, 1.471319, 1.019303, 1.537390]


CASES = {
    "local_yz_small_20wp": {
        "steps": 20,
        "left_delta": [-20.0, -25.0, -25.0, -0.010, -0.010, 0.020],
        "right_delta": [-20.0, 25.0, -25.0, -0.010, 0.010, -0.020],
    },
    "local_yz_medium_30wp": {
        "steps": 30,
        "left_delta": [-35.0, -45.0, -45.0, -0.020, -0.020, 0.045],
        "right_delta": [-35.0, 45.0, -45.0, -0.020, 0.020, -0.045],
    },
    "local_asym_sync_30wp": {
        "steps": 30,
        "left_delta": [-55.0, -20.0, -35.0, -0.015, -0.025, 0.055],
        "right_delta": [-15.0, 55.0, -35.0, -0.015, 0.025, -0.055],
    },
    "local_pose_yaw_40wp": {
        "steps": 40,
        "left_delta": [-45.0, -50.0, -55.0, -0.030, -0.030, 0.080],
        "right_delta": [-45.0, 50.0, -55.0, -0.030, 0.030, -0.080],
    },
}


def interp(start: list[float], delta: list[float], s: float) -> list[float]:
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
            left = interp(LEFT_START, left_delta, s)
            right = interp(RIGHT_START, right_delta, s)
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
    parser = argparse.ArgumentParser(description="Generate local current-pose waypoint cases.")
    parser.add_argument("--out-dir", type=Path, default=Path("examples/current_pose_local_search"))
    args = parser.parse_args()

    for name in sorted(CASES):
        print(write_case(args.out_dir, name, CASES[name]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
