#!/usr/bin/env python3
import argparse
import csv
import json
import signal
import sys
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


def stamp_to_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def stamp_to_ms(stamp) -> int:
    return stamp_to_ns(stamp) // 1_000_000


def camera_info_to_dict(msg: CameraInfo):
    return {
        "width": msg.width,
        "height": msg.height,
        "distortion_model": msg.distortion_model,
        "d": list(msg.d),
        "k": list(msg.k),
        "r": list(msg.r),
        "p": list(msg.p),
        "binning_x": msg.binning_x,
        "binning_y": msg.binning_y,
        "header": {
            "frame_id": msg.header.frame_id,
            "stamp_ns": stamp_to_ns(msg.header.stamp),
        },
    }


class RGBDEpisodeSaver(Node):
    def __init__(self, args):
        super().__init__("rgbd_episode_saver")
        self.args = args
        self.bridge = CvBridge()
        self.frame_index = 0
        self.color_info_msg = None
        self.depth_info_msg = None
        self.color_info_written = False
        self.depth_info_written = False

        self.episode_dir = Path(args.episode_dir)
        self.rgb_dir = self.episode_dir / "rgb"
        self.depth_dir = self.episode_dir / "depth"
        self.camera_info_dir = self.episode_dir / "camera_info"
        self.rgb_dir.mkdir(parents=True, exist_ok=True)
        self.depth_dir.mkdir(parents=True, exist_ok=True)
        self.camera_info_dir.mkdir(parents=True, exist_ok=True)

        self.index_path = self.episode_dir / "rgbd_index.csv"
        self.meta_path = self.episode_dir / "camera_capture_meta.json"
        self.index_file = self.index_path.open("w", newline="")
        self.index_writer = csv.writer(self.index_file)
        self.index_writer.writerow(
            [
                "episode_id",
                "frame_index",
                "color_stamp_ns",
                "color_epoch_ms",
                "depth_stamp_ns",
                "depth_epoch_ms",
                "sync_dt_ms",
                "color_path",
                "depth_path",
                "depth_format",
            ]
        )

        self.color_info_sub = self.create_subscription(
            CameraInfo,
            args.color_info_topic,
            self.on_color_info,
            qos_profile_sensor_data,
        )
        self.depth_info_sub = self.create_subscription(
            CameraInfo,
            args.depth_info_topic,
            self.on_depth_info,
            qos_profile_sensor_data,
        )

        self.color_sub = Subscriber(
            self, Image, args.color_topic, qos_profile=qos_profile_sensor_data
        )
        self.depth_sub = Subscriber(
            self, Image, args.depth_topic, qos_profile=qos_profile_sensor_data
        )

        self.sync = ApproximateTimeSynchronizer(
            [self.color_sub, self.depth_sub],
            queue_size=args.queue_size,
            slop=args.slop,
        )
        self.sync.registerCallback(self.on_rgbd_pair)

        self.started_ns = self.get_clock().now().nanoseconds
        self.get_logger().info(
            f"Saving RGBD episode '{args.episode_id}' into {self.episode_dir}"
        )

    def on_color_info(self, msg: CameraInfo):
        self.color_info_msg = msg
        if not self.color_info_written:
            path = self.camera_info_dir / "color_camera_info.json"
            path.write_text(
                json.dumps(camera_info_to_dict(msg), ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
            self.color_info_written = True

    def on_depth_info(self, msg: CameraInfo):
        self.depth_info_msg = msg
        if not self.depth_info_written:
            path = self.camera_info_dir / "depth_camera_info.json"
            path.write_text(
                json.dumps(camera_info_to_dict(msg), ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
            self.depth_info_written = True

    def save_depth(self, depth_msg: Image, stem: str):
        depth_img = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
        if depth_img.dtype in (np.uint16, np.uint8):
            depth_path = self.depth_dir / f"{stem}.png"
            cv2.imwrite(str(depth_path), depth_img)
            return depth_path, "png"

        depth_path = self.depth_dir / f"{stem}.npy"
        np.save(depth_path, depth_img)
        return depth_path, "npy"

    def on_rgbd_pair(self, color_msg: Image, depth_msg: Image):
        self.frame_index += 1

        color_stamp_ns = stamp_to_ns(color_msg.header.stamp)
        depth_stamp_ns = stamp_to_ns(depth_msg.header.stamp)
        color_epoch_ms = color_stamp_ns // 1_000_000
        depth_epoch_ms = depth_stamp_ns // 1_000_000
        sync_dt_ms = (depth_stamp_ns - color_stamp_ns) / 1_000_000.0

        stem = f"frame_{self.frame_index:06d}_{color_stamp_ns}"

        color_img = self.bridge.imgmsg_to_cv2(color_msg, desired_encoding="bgr8")
        color_path = self.rgb_dir / f"{stem}.png"
        cv2.imwrite(str(color_path), color_img)

        depth_path, depth_format = self.save_depth(depth_msg, stem)

        self.index_writer.writerow(
            [
                self.args.episode_id,
                self.frame_index,
                color_stamp_ns,
                color_epoch_ms,
                depth_stamp_ns,
                depth_epoch_ms,
                f"{sync_dt_ms:.3f}",
                color_path.name,
                depth_path.name,
                depth_format,
            ]
        )
        self.index_file.flush()

        if self.frame_index % 10 == 0:
            self.get_logger().info(f"saved {self.frame_index} RGBD pairs")

    def close(self):
        if self.index_file.closed:
            return

        ended_ns = self.get_clock().now().nanoseconds
        meta = {
            "episode_id": self.args.episode_id,
            "episode_dir": str(self.episode_dir),
            "color_topic": self.args.color_topic,
            "depth_topic": self.args.depth_topic,
            "color_info_topic": self.args.color_info_topic,
            "depth_info_topic": self.args.depth_info_topic,
            "frames_saved": self.frame_index,
            "started_monotonic_ns": self.started_ns,
            "ended_monotonic_ns": ended_ns,
            "index_csv": str(self.index_path),
        }
        self.meta_path.write_text(
            json.dumps(meta, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
        self.index_file.close()


def main():
    parser = argparse.ArgumentParser(description="同步保存 RGBD 图像到 episode 目录")
    parser.add_argument("--episode-dir", required=True, help="episode 目录")
    parser.add_argument("--episode-id", required=True, help="episode id")
    parser.add_argument(
        "--color-topic",
        default="/camera/color/image_raw",
        help="RGB 图像 topic",
    )
    parser.add_argument(
        "--depth-topic",
        default="/camera/depth/image_raw",
        help="Depth 图像 topic",
    )
    parser.add_argument(
        "--color-info-topic",
        default="/camera/color/camera_info",
        help="RGB camera_info topic",
    )
    parser.add_argument(
        "--depth-info-topic",
        default="/camera/depth/camera_info",
        help="Depth camera_info topic",
    )
    parser.add_argument("--queue-size", type=int, default=30, help="同步队列长度")
    parser.add_argument(
        "--slop", type=float, default=0.05, help="Approximate sync 容差，单位秒"
    )
    args = parser.parse_args()

    rclpy.init(args=None)
    node = RGBDEpisodeSaver(args)

    def shutdown_handler(signum, frame):
        node.get_logger().info("收到停止信号，正在结束 RGBD 保存...")
        rclpy.shutdown()

    signal.signal(signal.SIGINT, shutdown_handler)
    signal.signal(signal.SIGTERM, shutdown_handler)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"RGBD 保存程序异常退出: {exc}", file=sys.stderr)
        raise
