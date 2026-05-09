#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="$ROOT_DIR/build"
EPISODE_ROOT="$ROOT_DIR/logs/episodes"

ROBOT_IP="${1:-10.5.5.100}"
LOCAL_IP="${2:-10.5.5.107}"
SAMPLE_MS="${3:-50}"
EXT_ID="${4:-0}"
CAMERA_PREFIX="${5:-/camera}"
TASK_ID="${6:-dual_arm_ext_script_v1}"
TASK_TEXT="${7:-Move both arms and the external axis through the scripted four-step sequence.}"

EPISODE_ID="episode_$(date +%Y%m%d_%H%M%S)"
EPISODE_DIR="$EPISODE_ROOT/$EPISODE_ID"
ROBOT_CSV="$EPISODE_DIR/robot.csv"
ROBOT_META="$EPISODE_DIR/robot_meta.json"
CAMERA_DIR="$EPISODE_DIR/camera_capture"
EPISODE_MANIFEST="$EPISODE_DIR/episode_manifest.json"

COLOR_TOPIC="${CAMERA_PREFIX}/color/image_raw"
DEPTH_TOPIC="${CAMERA_PREFIX}/depth/image_raw"
COLOR_INFO_TOPIC="${CAMERA_PREFIX}/color/camera_info"
DEPTH_INFO_TOPIC="${CAMERA_PREFIX}/depth/camera_info"

mkdir -p "$CAMERA_DIR"
export LD_LIBRARY_PATH="$ROOT_DIR/lib:${LD_LIBRARY_PATH:-}"

if ! command -v ros2 >/dev/null 2>&1; then
  echo "ros2 命令不可用。请先 source 你的 ROS2 环境。" >&2
  exit 2
fi

python3 - "$EPISODE_MANIFEST" "$EPISODE_ID" "$ROBOT_CSV" "$ROBOT_META" "$CAMERA_DIR" \
  "$ROBOT_IP" "$LOCAL_IP" "$SAMPLE_MS" "$EXT_ID" "$CAMERA_PREFIX" "$COLOR_TOPIC" \
  "$DEPTH_TOPIC" "$COLOR_INFO_TOPIC" "$DEPTH_INFO_TOPIC" "$TASK_ID" "$TASK_TEXT" <<'PY'
import json
import sys

(manifest_path, episode_id, robot_csv, robot_meta, camera_dir, robot_ip, local_ip,
 sample_ms, ext_id, camera_prefix, color_topic, depth_topic, color_info_topic,
 depth_info_topic, task_id, task_text) = sys.argv[1:]

data = {
    "episode_id": episode_id,
    "robot_csv": robot_csv,
    "robot_meta": robot_meta,
    "camera_dir": camera_dir,
    "robot_ip": robot_ip,
    "local_ip": local_ip,
    "sample_ms": int(sample_ms),
    "ext_id": int(ext_id),
    "camera_prefix": camera_prefix,
    "color_topic": color_topic,
    "depth_topic": depth_topic,
    "color_info_topic": color_info_topic,
    "depth_info_topic": depth_info_topic,
    "task_id": task_id,
    "task_text": task_text,
}

with open(manifest_path, "w", encoding="utf-8") as f:
    json.dump(data, f, ensure_ascii=False, indent=2)
    f.write("\n")
PY

echo "Episode ID: $EPISODE_ID"
echo "Episode dir: $EPISODE_DIR"
echo "Saving RGBD images -> $CAMERA_DIR"

python3 "$ROOT_DIR/tools/save_rgbd_episode.py" \
  --episode-dir "$CAMERA_DIR" \
  --episode-id "$EPISODE_ID" \
  --color-topic "$COLOR_TOPIC" \
  --depth-topic "$DEPTH_TOPIC" \
  --color-info-topic "$COLOR_INFO_TOPIC" \
  --depth-info-topic "$DEPTH_INFO_TOPIC" &
CAM_PID=$!

cleanup() {
  if kill -0 "$CAM_PID" >/dev/null 2>&1; then
    kill -INT "$CAM_PID" >/dev/null 2>&1 || true
    wait "$CAM_PID" >/dev/null 2>&1 || true
  fi
}
trap cleanup EXIT INT TERM

sleep 2

echo "Running ljh -> $ROBOT_CSV"
"$BUILD_DIR/ljh" "$ROBOT_IP" "$LOCAL_IP" "$ROBOT_CSV" "$SAMPLE_MS" "$EXT_ID" "$TASK_ID" "$TASK_TEXT" "$EPISODE_ID"

cleanup
trap - EXIT INT TERM

echo
echo "Episode finished."
echo "Robot CSV:   $ROBOT_CSV"
echo "Robot meta:  $ROBOT_META"
echo "Camera dir:  $CAMERA_DIR"
echo "Manifest:    $EPISODE_MANIFEST"
