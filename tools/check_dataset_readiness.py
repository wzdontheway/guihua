#!/usr/bin/env python3
from __future__ import annotations

import json
from pathlib import Path


def find_any(root: Path, patterns: list[str]) -> list[Path]:
    matches: list[Path] = []
    for pattern in patterns:
        matches.extend(root.rglob(pattern))
    return sorted(set(matches))


def filter_real_handeye_results(items: list[Path]) -> list[Path]:
    filtered: list[Path] = []
    for item in items:
        lower_name = item.name.lower()
        if "template" in lower_name:
            continue
        filtered.append(item)
    return filtered


def print_group(title: str, items: list[Path]) -> None:
    print(f"\n[{title}]")
    if items:
        for item in items[:10]:
            print(f"FOUND  {item}")
        if len(items) > 10:
            print(f"... and {len(items) - 10} more")
    else:
        print("MISSING")


def main() -> None:
    root = Path(__file__).resolve().parents[1]

    checks = {
        "handeye_result": ["*handeye*.json", "*extrinsic*.json", "*transform*.json", "*matrix*.json"],
        "camera_intrinsics": ["*camera_info*.yaml", "*camera_intrinsics*.json", "*intrinsics*.json", "*intrinsics*.yaml"],
        "robot_logs": ["joint_ext_log.txt", "*.csv"],
        "rgb_images": ["*.png", "*.jpg", "*.jpeg"],
        "depth_images": ["*depth*.png", "*depth*.tiff", "*depth*.npy"],
        "task_labels": ["*episode*.json", "*labels*.json", "*task*.json"],
    }

    print(f"Root: {root}")
    summary: dict[str, bool] = {}
    for name, patterns in checks.items():
        matches = find_any(root, patterns)
        if name == "handeye_result":
            matches = filter_real_handeye_results(matches)
        print_group(name, matches)
        summary[name] = len(matches) > 0

    print("\n[Summary]")
    print(json.dumps(summary, indent=2, ensure_ascii=False))

    print("\n[Interpretation]")
    if summary["robot_logs"] and summary["rgb_images"]:
        print("Robot-state logs and images are both present.")
    else:
        print("Basic multimodal collection is incomplete.")

    if not summary["handeye_result"]:
        print("Final hand-eye result file is still missing.")

    if not summary["camera_intrinsics"]:
        print("Real camera intrinsics file is still missing.")

    if not summary["task_labels"]:
        print("Task / episode metadata is still missing, so this is not yet VLA-ready.")


if __name__ == "__main__":
    main()
