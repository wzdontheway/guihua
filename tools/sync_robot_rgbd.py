#!/usr/bin/env python3
import argparse
import csv
import sqlite3
from bisect import bisect_left
from pathlib import Path


def normalize_header(name: str) -> str:
    return name[2:] if name.startswith("# ") else name


def load_robot_rows(robot_csv: Path):
    with robot_csv.open(newline="") as f:
        reader = csv.reader(f)
        header = next(reader)
        header = [normalize_header(h) for h in header]
        rows = []
        for raw in reader:
            if not raw:
                continue
            row = dict(zip(header, raw))
            row["epoch_ms"] = int(float(row["epoch_ms"]))
            rows.append(row)
    return rows


def find_db3_file(bag_dir: Path) -> Path:
    db3_files = sorted(bag_dir.glob("*.db3"))
    if not db3_files:
        raise FileNotFoundError(
            f"在 {bag_dir} 下没有找到 .db3 文件。请用 `ros2 bag record -s sqlite3` 录制。"
        )
    return db3_files[0]


def load_topic_timestamps(bag_dir: Path, topics):
    db3_file = find_db3_file(bag_dir)
    conn = sqlite3.connect(str(db3_file))
    cur = conn.cursor()

    placeholders = ",".join("?" for _ in topics)
    query = f"""
        SELECT topics.name, messages.timestamp
        FROM messages
        JOIN topics ON messages.topic_id = topics.id
        WHERE topics.name IN ({placeholders})
        ORDER BY messages.timestamp ASC
    """
    data = {topic: [] for topic in topics}
    for topic_name, timestamp_ns in cur.execute(query, topics):
        data[topic_name].append(int(timestamp_ns))

    conn.close()
    return data


def load_camera_index(camera_index_csv: Path):
    color_list = []
    depth_list = []
    with camera_index_csv.open(newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            if row.get("color_stamp_ns"):
                color_list.append(
                    {
                        "timestamp_ns": int(row["color_stamp_ns"]),
                        "path": row.get("color_path", ""),
                    }
                )
            if row.get("depth_stamp_ns"):
                depth_list.append(
                    {
                        "timestamp_ns": int(row["depth_stamp_ns"]),
                        "path": row.get("depth_path", ""),
                    }
                )
    return {"color": color_list, "depth": depth_list}


def nearest_timestamp(ts_ns_list, target_ms):
    if not ts_ns_list:
        return None
    target_ns = target_ms * 1_000_000
    idx = bisect_left(ts_ns_list, target_ns)
    candidates = []
    if idx < len(ts_ns_list):
        candidates.append(ts_ns_list[idx])
    if idx > 0:
        candidates.append(ts_ns_list[idx - 1])
    best = min(candidates, key=lambda ts: abs(ts - target_ns))
    return best


def nearest_entry(entries, target_ms):
    if not entries:
        return None
    target_ns = target_ms * 1_000_000
    values = [item["timestamp_ns"] for item in entries]
    idx = bisect_left(values, target_ns)
    candidates = []
    if idx < len(entries):
        candidates.append(entries[idx])
    if idx > 0:
        candidates.append(entries[idx - 1])
    return min(candidates, key=lambda item: abs(item["timestamp_ns"] - target_ns))


def main():
    parser = argparse.ArgumentParser(
        description="按最近时间戳将机器人 CSV 对齐到 RGBD bag 或 RGBD 索引帧。"
    )
    parser.add_argument("--robot-csv", required=True, help="机器人侧 CSV 路径")
    parser.add_argument("--bag-dir", help="ros2 bag 目录（sqlite3）")
    parser.add_argument(
        "--camera-index-csv",
        help="由 save_rgbd_episode.py 生成的 rgbd_index.csv",
    )
    parser.add_argument(
        "--color-topic",
        default="/camera/color/image_raw",
        help="RGB topic 名称",
    )
    parser.add_argument(
        "--depth-topic",
        default="/camera/depth/image_raw",
        help="Depth topic 名称",
    )
    parser.add_argument(
        "--output-csv",
        required=True,
        help="输出的对齐结果 CSV 路径",
    )
    args = parser.parse_args()

    robot_csv = Path(args.robot_csv)
    output_csv = Path(args.output_csv)

    robot_rows = load_robot_rows(robot_csv)
    use_camera_index = bool(args.camera_index_csv)

    if use_camera_index:
        camera_index = load_camera_index(Path(args.camera_index_csv))
    else:
        if not args.bag_dir:
            raise ValueError("必须提供 --bag-dir 或 --camera-index-csv 其中之一。")
        topic_timestamps = load_topic_timestamps(
            Path(args.bag_dir), [args.color_topic, args.depth_topic]
        )

    output_csv.parent.mkdir(parents=True, exist_ok=True)
    with output_csv.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "episode_id",
                "task_id",
                "robot_epoch_ms",
                "robot_timestamp",
                "step",
                "phase",
                "action_name",
                "color_topic",
                "color_timestamp_ns",
                "color_epoch_ms",
                "color_dt_ms",
                "color_path",
                "depth_topic",
                "depth_timestamp_ns",
                "depth_epoch_ms",
                "depth_dt_ms",
                "depth_path",
            ]
        )

        for row in robot_rows:
            robot_ms = row["epoch_ms"]

            if use_camera_index:
                color_entry = nearest_entry(camera_index["color"], robot_ms)
                depth_entry = nearest_entry(camera_index["depth"], robot_ms)
                color_ns = color_entry["timestamp_ns"] if color_entry else None
                depth_ns = depth_entry["timestamp_ns"] if depth_entry else None
                color_path = color_entry["path"] if color_entry else ""
                depth_path = depth_entry["path"] if depth_entry else ""
            else:
                color_ns = nearest_timestamp(topic_timestamps[args.color_topic], robot_ms)
                depth_ns = nearest_timestamp(topic_timestamps[args.depth_topic], robot_ms)
                color_path = ""
                depth_path = ""

            color_ms = color_ns // 1_000_000 if color_ns is not None else ""
            depth_ms = depth_ns // 1_000_000 if depth_ns is not None else ""
            color_dt = color_ms - robot_ms if color_ns is not None else ""
            depth_dt = depth_ms - robot_ms if depth_ns is not None else ""

            writer.writerow(
                [
                    row.get("episode_id", ""),
                    row.get("task_id", ""),
                    robot_ms,
                    row.get("timestamp", ""),
                    row.get("step", ""),
                    row.get("phase", ""),
                    row.get("action_name", ""),
                    args.color_topic,
                    color_ns if color_ns is not None else "",
                    color_ms,
                    color_dt,
                    color_path,
                    args.depth_topic,
                    depth_ns if depth_ns is not None else "",
                    depth_ms,
                    depth_dt,
                    depth_path,
                ]
            )

    print(f"已输出对齐结果: {output_csv}")


if __name__ == "__main__":
    main()
