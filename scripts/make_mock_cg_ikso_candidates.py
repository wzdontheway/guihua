#!/usr/bin/env python3
"""Create mock dual-arm IK candidates for offline optimizer testing.

This does not model the real JAKA kinematics. It only creates a candidate CSV
with the same format as collect_dual_ik_candidates.cpp so that the candidate
graph and baseline code can be tested without robot access.
"""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path


LEFT_BASE = [-25.0, -5.0, 0.0, -42.0, 100.0, -60.0, 15.0]
RIGHT_BASE = [25.0, -10.0, 0.0, -42.0, -100.0, 36.0, 0.0]


def add(a: list[float], b: list[float]) -> list[float]:
    return [x + y for x, y in zip(a, b)]


def make_path(base: list[float], step: int, arm_sign: float) -> list[float]:
    s = step / 11.0
    return [
        base[0] + arm_sign * 18.0 * s,
        base[1] - 12.0 * s,
        base[2] + arm_sign * 10.0 * math.sin(math.pi * s),
        base[3] + 18.0 * s,
        base[4] - arm_sign * 16.0 * s,
        base[5] + 9.0 * math.sin(0.5 * math.pi * s),
        base[6] - arm_sign * 12.0 * s,
    ]


def candidate_offsets(step: int) -> list[tuple[str, list[float], float]]:
    # branch_bad_start is attractive early but becomes close to joint limit.
    # Greedy may pick it; DP can avoid it by considering later cost.
    late_penalty = max(0.0, step - 4) * 7.0
    safe_jump = 0.0 if step < 6 else 24.0
    return [
        (
            "safe_seed",
            [safe_jump, -0.5 * safe_jump, 0.4 * safe_jump, 0.2 * safe_jump, 0.0, 0.0, 0.0],
            32.0,
        ),
        ("branch_smooth", [7.0, -4.0, 5.0, -3.0, 6.0, -2.0, 4.0], 48.0),
        (
            "branch_bad_start",
            [-4.0, 4.0, -5.0, 5.0 + late_penalty, -6.0, 3.0, -4.0],
            max(4.0, 55.0 - late_penalty),
        ),
        ("branch_sync", [2.0, -2.0, 8.0, -1.0, 4.0, -5.0, 3.0], 34.0),
    ]


def write_row(writer: csv.writer, step: int, arm: str, seed: str, q: list[float], margin: float) -> None:
    seed_q = [0.0] * 7
    pos_err = 0.15 + 0.02 * (step % 3)
    rot_err = math.radians(0.2 + 0.03 * (step % 4))
    writer.writerow(
        [
            step,
            arm,
            seed,
            0,
            0,
            1,
            1,
            f"{pos_err:.6f}",
            f"{rot_err:.8f}",
            f"{margin:.6f}",
            "10.000000",
            *[f"{v:.6f}" for v in seed_q],
            *[f"{v:.6f}" for v in q],
        ]
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="Create mock CG-IKSO candidate CSV.")
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--steps", type=int, default=12)
    args = parser.parse_args()

    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "step",
                "arm",
                "seed_name",
                "ik_ret",
                "fk_ret",
                "valid",
                "unique",
                "fk_pos_err_mm",
                "fk_rot_err_rad",
                "min_margin_deg",
                "seed_delta_max_deg",
                *[f"seed_q{i}_deg" for i in range(1, 8)],
                *[f"q{i}_deg" for i in range(1, 8)],
            ]
        )

        for step in range(args.steps):
            left_nominal = make_path(LEFT_BASE, step, arm_sign=1.0)
            right_nominal = make_path(RIGHT_BASE, step, arm_sign=-1.0)
            for seed, offset, margin in candidate_offsets(step):
                write_row(writer, step, "left", seed, add(left_nominal, offset), margin)
                right_offset = [-v * 0.85 for v in offset]
                write_row(writer, step, "right", seed, add(right_nominal, right_offset), margin - 2.0)

    print(f"wrote mock candidates to {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
