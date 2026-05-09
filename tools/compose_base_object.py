#!/usr/bin/env python3
from __future__ import annotations

import argparse
import json
from pathlib import Path

from compose_base_camera import (
    matmul,
    matrix_from_json,
    pose_xyzrpy_to_matrix,
    pretty_matrix,
)


def copy_matrix(m: list[list[float]]) -> list[list[float]]:
    return [row[:] for row in m]


def load_matrix(path: Path) -> list[list[float]]:
    with path.open("r", encoding="utf-8") as f:
        data = json.load(f)
    if isinstance(data, dict):
        if "matrix" in data:
            data = data["matrix"]
        elif "T_cam_obj" in data:
            data = data["T_cam_obj"]
        elif "T_obj_cam" in data:
            data = data["T_obj_cam"]
    if not isinstance(data, list) or len(data) != 4 or any(len(row) != 4 for row in data):
        raise ValueError("Input JSON must contain a 4x4 matrix.")
    return [[float(v) for v in row] for row in data]


def parse_matrix_arg(raw: str) -> list[list[float]]:
    values = [float(v) for v in raw.split(",")]
    if len(values) != 16:
        raise ValueError("cam-obj-matrix must contain 16 comma-separated values.")
    return [values[i * 4 : (i + 1) * 4] for i in range(4)]


def convert_translation_unit(m: list[list[float]], unit: str) -> list[list[float]]:
    out = copy_matrix(m)
    if unit == "m":
        out[0][3] *= 1000.0
        out[1][3] *= 1000.0
        out[2][3] *= 1000.0
    return out


def invert_transform(t: list[list[float]]) -> list[list[float]]:
    rot_t = [
        [t[0][0], t[1][0], t[2][0]],
        [t[0][1], t[1][1], t[2][1]],
        [t[0][2], t[1][2], t[2][2]],
    ]
    trans = [t[0][3], t[1][3], t[2][3]]

    inv = [
        [rot_t[0][0], rot_t[0][1], rot_t[0][2], 0.0],
        [rot_t[1][0], rot_t[1][1], rot_t[1][2], 0.0],
        [rot_t[2][0], rot_t[2][1], rot_t[2][2], 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
    inv[0][3] = -(rot_t[0][0] * trans[0] + rot_t[0][1] * trans[1] + rot_t[0][2] * trans[2])
    inv[1][3] = -(rot_t[1][0] * trans[0] + rot_t[1][1] * trans[1] + rot_t[1][2] * trans[2])
    inv[2][3] = -(rot_t[2][0] * trans[0] + rot_t[2][1] * trans[1] + rot_t[2][2] * trans[2])
    return inv


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Compose T_base_obj from hand-eye, robot head/gripper pose, and vision output."
    )
    parser.add_argument(
        "--handeye",
        default=str(Path(__file__).resolve().parents[1] / "configs" / "cam0_handeye_result.json"),
        help="Path to hand-eye result JSON.",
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
    parser.add_argument(
        "--cam-obj-json",
        help="Path to a JSON file containing a 4x4 T_cam_obj or T_obj_cam matrix.",
    )
    parser.add_argument(
        "--cam-obj-matrix",
        help="Directly provide a 4x4 matrix as 16 comma-separated values.",
    )
    parser.add_argument(
        "--cam-obj-unit",
        choices=["mm", "m"],
        default="m",
        help="Translation unit used by the vision-side object pose.",
    )
    parser.add_argument(
        "--vision-direction",
        choices=["T_cam_obj", "T_obj_cam"],
        default="T_cam_obj",
        help="Whether the vision input is camera->object or object->camera.",
    )
    args = parser.parse_args()

    if bool(args.cam_obj_json) == bool(args.cam_obj_matrix):
        raise ValueError("Provide exactly one of --cam-obj-json or --cam-obj-matrix.")

    handeye = matrix_from_json(Path(args.handeye))
    t_gripper_cam = copy_matrix(handeye["T_gripper_cam"])
    t_gripper_cam_mm = convert_translation_unit(t_gripper_cam, handeye.get("translation_unit", "m"))

    base_gripper_pose = [float(v) for v in args.base_gripper_pose.split(",")]
    if len(base_gripper_pose) != 6:
        raise ValueError("base-gripper-pose must contain 6 comma-separated values.")
    t_base_gripper = pose_xyzrpy_to_matrix(
        base_gripper_pose,
        translation_unit=args.base_gripper_unit,
        rpy_order=args.rpy_order,
    )
    t_base_cam = matmul(t_base_gripper, t_gripper_cam_mm)

    if args.cam_obj_json:
        t_vision = load_matrix(Path(args.cam_obj_json))
    else:
        t_vision = parse_matrix_arg(args.cam_obj_matrix)
    t_vision = convert_translation_unit(t_vision, args.cam_obj_unit)
    t_cam_obj = t_vision if args.vision_direction == "T_cam_obj" else invert_transform(t_vision)

    t_base_obj = matmul(t_base_cam, t_cam_obj)

    print(
        json.dumps(
            {
                "gripper_frame_name": handeye["gripper_frame_name"],
                "rpy_order_assumption": args.rpy_order,
                "vision_input_direction": args.vision_direction,
                "vision_direction_used": "T_cam_obj",
                "T_base_cam_mm": t_base_cam,
                "T_cam_obj_mm": t_cam_obj,
                "T_base_obj_mm": t_base_obj,
            },
            indent=2,
            ensure_ascii=False,
        )
    )
    print()
    print(pretty_matrix("T_base_cam_mm", t_base_cam))
    print()
    print(pretty_matrix("T_cam_obj_mm", t_cam_obj))
    print()
    print(pretty_matrix("T_base_obj_mm", t_base_obj))


if __name__ == "__main__":
    main()
