#!/usr/bin/env python3
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Iterable


def matmul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    out = [[0.0] * len(b[0]) for _ in range(len(a))]
    for i in range(len(a)):
        for j in range(len(b[0])):
            out[i][j] = sum(a[i][k] * b[k][j] for k in range(len(b)))
    return out


def identity4() -> list[list[float]]:
    return [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def rx(angle: float) -> list[list[float]]:
    c, s = math.cos(angle), math.sin(angle)
    return [
        [1.0, 0.0, 0.0],
        [0.0, c, -s],
        [0.0, s, c],
    ]


def ry(angle: float) -> list[list[float]]:
    c, s = math.cos(angle), math.sin(angle)
    return [
        [c, 0.0, s],
        [0.0, 1.0, 0.0],
        [-s, 0.0, c],
    ]


def rz(angle: float) -> list[list[float]]:
    c, s = math.cos(angle), math.sin(angle)
    return [
        [c, -s, 0.0],
        [s, c, 0.0],
        [0.0, 0.0, 1.0],
    ]


def rot3_to_h(rot: list[list[float]]) -> list[list[float]]:
    out = identity4()
    for i in range(3):
        for j in range(3):
            out[i][j] = rot[i][j]
    return out


def pose_xyzrpy_to_matrix(
    pose: Iterable[float], translation_unit: str = "mm", rpy_order: str = "zyx"
) -> list[list[float]]:
    x, y, z, rr, pp, yy = [float(v) for v in pose]
    if translation_unit == "m":
        x *= 1000.0
        y *= 1000.0
        z *= 1000.0

    if rpy_order == "zyx":
        rot = matmul(matmul(rot3_to_h(rz(yy)), rot3_to_h(ry(pp))), rot3_to_h(rx(rr)))
    elif rpy_order == "xyz":
        rot = matmul(matmul(rot3_to_h(rx(rr)), rot3_to_h(ry(pp))), rot3_to_h(rz(yy)))
    else:
        raise ValueError("rpy_order must be one of: zyx, xyz")

    rot[0][3] = x
    rot[1][3] = y
    rot[2][3] = z
    return rot


def matrix_from_json(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def pretty_matrix(name: str, m: list[list[float]]) -> str:
    rows = ["[" + ", ".join(f"{v: .9f}" for v in row) + "]" for row in m]
    return f"{name} = [\n  " + ",\n  ".join(rows) + "\n]"


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Compose T_base_cam from T_base_gripper and T_gripper_cam."
    )
    parser.add_argument(
        "--handeye",
        default=str(Path(__file__).resolve().parents[1] / "configs" / "cam0_handeye_result.json"),
        help="Path to hand-eye result JSON."
    )
    parser.add_argument(
        "--base-gripper-pose",
        required=True,
        help="Robot pose as x,y,z,rx,ry,rz. Translation in mm by default.",
    )
    parser.add_argument(
        "--base-gripper-unit",
        choices=["mm", "m"],
        default="mm",
        help="Translation unit of base-gripper pose.",
    )
    parser.add_argument(
        "--rpy-order",
        choices=["zyx", "xyz"],
        default="zyx",
        help="Euler composition assumption for the robot pose.",
    )
    args = parser.parse_args()

    handeye = matrix_from_json(Path(args.handeye))
    t_gripper_cam = handeye["T_gripper_cam"]

    # Convert hand-eye translation from meters to millimeters to match JAKA SDK conventions.
    t_gripper_cam_mm = [row[:] for row in t_gripper_cam]
    t_gripper_cam_mm[0][3] *= 1000.0
    t_gripper_cam_mm[1][3] *= 1000.0
    t_gripper_cam_mm[2][3] *= 1000.0

    base_gripper_pose = [float(v) for v in args.base_gripper_pose.split(",")]
    if len(base_gripper_pose) != 6:
        raise ValueError("base-gripper-pose must contain 6 comma-separated values.")

    t_base_gripper = pose_xyzrpy_to_matrix(
        base_gripper_pose,
        translation_unit=args.base_gripper_unit,
        rpy_order=args.rpy_order,
    )
    t_base_cam = matmul(t_base_gripper, t_gripper_cam_mm)

    print(json.dumps({
        "gripper_frame_name": handeye["gripper_frame_name"],
        "rpy_order_assumption": args.rpy_order,
        "T_base_gripper_mm": t_base_gripper,
        "T_gripper_cam_mm": t_gripper_cam_mm,
        "T_base_cam_mm": t_base_cam
    }, indent=2, ensure_ascii=False))

    print()
    print(pretty_matrix("T_base_cam_mm", t_base_cam))


if __name__ == "__main__":
    main()
