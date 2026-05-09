#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="$ROOT_DIR/build"
LOG_DIR="$ROOT_DIR/logs"

MODE="${1:-ljh}"
ROBOT_IP="${2:-10.5.5.100}"
LOCAL_IP="${3:-10.5.5.107}"
SAMPLE_MS="${4:-50}"
EXT_ID="${5:-0}"

mkdir -p "$LOG_DIR"
export LD_LIBRARY_PATH="$ROOT_DIR/lib:${LD_LIBRARY_PATH:-}"

TIMESTAMP="$(date +%Y%m%d_%H%M%S)"

case "$MODE" in
  getdata)
    OUTPUT_FILE="$LOG_DIR/getdata_${TIMESTAMP}.csv"
    DURATION_S="${6:-10}"
    echo "Running getdata -> $OUTPUT_FILE"
    exec "$BUILD_DIR/getdata" "$ROBOT_IP" "$LOCAL_IP" "$OUTPUT_FILE" "$SAMPLE_MS" "$DURATION_S" "$EXT_ID"
    ;;
  ljh|cargo)
    OUTPUT_FILE="$LOG_DIR/robot_episode_${TIMESTAMP}.csv"
    echo "Running ljh -> $OUTPUT_FILE"
    exec "$BUILD_DIR/ljh" "$ROBOT_IP" "$LOCAL_IP" "$OUTPUT_FILE" "$SAMPLE_MS" "$EXT_ID"
    ;;
  *)
    echo "Usage:"
    echo "  $0 [ljh|getdata] [robot_ip] [local_ip] [sample_ms] [ext_id] [duration_s_for_getdata]"
    exit 1
    ;;
esac
