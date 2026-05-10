#!/usr/bin/env bash
set -euo pipefail

robot_ip="${1:-10.5.5.100}"
arm_id="${2:-0}"

mkdir -p build/sdk_baseline

./build/sdk_baseline_path build/path_ik_800_0_400.csv \
  build/sdk_baseline/exp00_800_0_400_sdk.csv "$robot_ip" "$arm_id"

./build/sdk_baseline_path build/path_exp01_780_-80_420.csv \
  build/sdk_baseline/exp01_780_-80_420_sdk.csv "$robot_ip" "$arm_id"

./build/sdk_baseline_path build/path_exp02_760_70_410.csv \
  build/sdk_baseline/exp02_760_70_410_sdk.csv "$robot_ip" "$arm_id"

./build/sdk_baseline_path build/path_exp03_700_0_430.csv \
  build/sdk_baseline/exp03_700_0_430_sdk.csv "$robot_ip" "$arm_id"

./build/sdk_baseline_path build/path_exp04_return_800_0_400.csv \
  build/sdk_baseline/exp04_return_800_0_400_sdk.csv "$robot_ip" "$arm_id"

./build/sdk_baseline_path build/path_photo_far_650_-180_450.csv \
  build/sdk_baseline/photo_far_650_-180_450_sdk.csv "$robot_ip" "$arm_id"

./build/sdk_baseline_path build/path_photo_far2_820_120_390.csv \
  build/sdk_baseline/photo_far2_820_120_390_sdk.csv "$robot_ip" "$arm_id"
