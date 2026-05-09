#!/usr/bin/env python3
import json
import os
import sys
import threading
import time
from typing import Optional, Tuple

import cv2
import numpy as np
import rclpy
import trimesh
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

# ---------- Paths ----------
FOUNDATIONPOSE_ROOT = "/workspace/FoundationPose"
MYCPP_BUILD = "/workspace/FoundationPose/mycpp/build"
sys.path.insert(0, FOUNDATIONPOSE_ROOT)
sys.path.insert(0, MYCPP_BUILD)

from estimater import FoundationPose, PoseRefinePredictor, ScorePredictor
from Utils import draw_posed_3d_box, draw_xyz_axis

# ---------- Config ----------
MESH_FILE = "/workspace/known_object_pose/models/basket/basket.obj"
OUTPUT_DIR = "/workspace/known_object_pose/output"
DEBUG_DIR = "/workspace/known_object_pose/output/debug"

COLOR_TOPIC = "/camera/color/image_raw"
DEPTH_TOPIC = "/camera/depth/image_raw"
INFO_TOPIC = "/camera/color/camera_info"
MASK_TOPIC = "/sam3/mask"

VIS_TOPIC = "/known_pose/vis"
STATUS_TOPIC = "/known_pose/status"

# ---- latency/robustness balance ----
PROCESS_HZ = 10.0
DEPTH_NEAR = 0.50
DEPTH_FAR = 1.64
REGISTER_ITER = 2
TRACK_ITER = 1
AXIS_SCALE = 0.05
MIN_MASK_PIXELS = 200
SAVE_EVERY_N = 50
STATUS_EVERY_N = 1

# mask cleanup
ERODE_K = 3
ERODE_ITER = 1
MAX_COMPONENT_ONLY = True
MASK_DEPTH_BAND = 0.06

# recenter logic
CHECK_EVERY = 5
CENTER_ERR_TH = 50.0
IOU_TH = 0.08
FORCE_REINIT_EVERY = 30
MASK_BBOX_MARGIN = 12


def ensure_dir(path: str) -> None:
    os.makedirs(path, exist_ok=True)


def to_bgr_image(msg: Image, bridge: CvBridge) -> np.ndarray:
    arr = bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
    arr = np.asarray(arr)
    enc = (msg.encoding or "").lower()

    if arr.ndim == 2:
        return cv2.cvtColor(arr, cv2.COLOR_GRAY2BGR)
    if enc == "bgr8":
        return np.ascontiguousarray(arr)
    if enc == "rgb8":
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
    if enc == "bgra8":
        return cv2.cvtColor(arr, cv2.COLOR_BGRA2BGR)
    if enc == "rgba8":
        return cv2.cvtColor(arr, cv2.COLOR_RGBA2BGR)
    if arr.ndim == 3 and arr.shape[2] >= 3:
        return np.ascontiguousarray(arr[:, :, :3])
    raise ValueError(f"Unsupported color image shape/encoding: {arr.shape}, {msg.encoding}")


def preprocess_depth(depth: np.ndarray) -> np.ndarray:
    if depth.dtype == np.uint16:
        depth = depth.astype(np.float32) / 1000.0
    else:
        depth = depth.astype(np.float32)
    depth[~np.isfinite(depth)] = 0
    depth[(depth < DEPTH_NEAR) | (depth > DEPTH_FAR)] = 0
    return np.ascontiguousarray(depth)


def save_pose_json(T: np.ndarray, frame_id: str, save_path: str) -> None:
    T_mm = T.copy()
    T_mm[:3, 3] *= 1000.0
    out = {
        "frame_id": frame_id,
        "timestamp": time.time(),
        "T_ob_in_cam_m": T.tolist(),
        "T_ob_in_cam_mm": T_mm.tolist(),
    }
    with open(save_path, "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2)


def mask_bbox(mask: np.ndarray) -> Optional[Tuple[int, int, int, int]]:
    ys, xs = np.where(mask > 0)
    if len(xs) == 0 or len(ys) == 0:
        return None
    return int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())


def expand_bbox(box: Tuple[int, int, int, int], img_wh: Tuple[int, int], margin: int) -> Tuple[int, int, int, int]:
    x1, y1, x2, y2 = box
    w, h = img_wh
    x1 = max(0, x1 - margin)
    y1 = max(0, y1 - margin)
    x2 = min(w - 1, x2 + margin)
    y2 = min(h - 1, y2 + margin)
    return int(x1), int(y1), int(x2), int(y2)


def bbox_center(box: Tuple[int, int, int, int]) -> Tuple[float, float]:
    x1, y1, x2, y2 = box
    return ((x1 + x2) * 0.5, (y1 + y2) * 0.5)


def bbox_iou(a: Tuple[int, int, int, int], b: Tuple[int, int, int, int]) -> float:
    ax1, ay1, ax2, ay2 = a
    bx1, by1, bx2, by2 = b
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    iw, ih = max(0, ix2 - ix1 + 1), max(0, iy2 - iy1 + 1)
    inter = iw * ih
    if inter <= 0:
        return 0.0
    area_a = max(0, ax2 - ax1 + 1) * max(0, ay2 - ay1 + 1)
    area_b = max(0, bx2 - bx1 + 1) * max(0, by2 - by1 + 1)
    union = area_a + area_b - inter
    return float(inter) / float(max(union, 1))


def largest_component(mask: np.ndarray) -> np.ndarray:
    num, labels, stats, _ = cv2.connectedComponentsWithStats((mask > 0).astype(np.uint8), connectivity=8)
    if num <= 1:
        return (mask > 0).astype(np.uint8) * 255
    areas = stats[1:, cv2.CC_STAT_AREA]
    idx = 1 + int(np.argmax(areas))
    return ((labels == idx).astype(np.uint8) * 255)


def refine_mask(mask: np.ndarray, depth: np.ndarray) -> np.ndarray:
    m = (mask > 0).astype(np.uint8) * 255
    if MAX_COMPONENT_ONLY:
        m = largest_component(m)
    if ERODE_K > 1 and ERODE_ITER > 0:
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (ERODE_K, ERODE_K))
        m = cv2.erode(m, kernel, iterations=ERODE_ITER)
    # depth band around median mask depth
    idx = (m > 0) & (depth > 0)
    if np.count_nonzero(idx) >= 50:
        z = depth[idx]
        z_med = float(np.median(z))
        keep = idx & (np.abs(depth - z_med) <= MASK_DEPTH_BAND)
        m = (keep.astype(np.uint8) * 255)
        if MAX_COMPONENT_ONLY:
            m = largest_component(m)
    return m


def project_pose_bbox(K: np.ndarray, ob_in_cam: np.ndarray, bounds: np.ndarray, img_wh: Tuple[int, int]) -> Optional[Tuple[int, int, int, int]]:
    mins = bounds[0]
    maxs = bounds[1]
    corners = np.array([
        [mins[0], mins[1], mins[2]], [mins[0], mins[1], maxs[2]],
        [mins[0], maxs[1], mins[2]], [mins[0], maxs[1], maxs[2]],
        [maxs[0], mins[1], mins[2]], [maxs[0], mins[1], maxs[2]],
        [maxs[0], maxs[1], mins[2]], [maxs[0], maxs[1], maxs[2]],
    ], dtype=np.float32)
    R = ob_in_cam[:3, :3]
    t = ob_in_cam[:3, 3]
    pts_cam = (R @ corners.T).T + t[None, :]
    if np.any(pts_cam[:, 2] <= 1e-6):
        return None
    proj = (K @ pts_cam.T).T
    uv = proj[:, :2] / proj[:, 2:3]
    w, h = img_wh
    x1 = int(np.clip(np.min(uv[:, 0]), 0, w - 1))
    y1 = int(np.clip(np.min(uv[:, 1]), 0, h - 1))
    x2 = int(np.clip(np.max(uv[:, 0]), 0, w - 1))
    y2 = int(np.clip(np.max(uv[:, 1]), 0, h - 1))
    if x2 <= x1 or y2 <= y1:
        return None
    return x1, y1, x2, y2




def pose_is_drawable(K: np.ndarray, ob_in_cam: np.ndarray, bounds: np.ndarray, img_wh: Tuple[int, int]) -> bool:
    if ob_in_cam is None:
        return False
    ob_in_cam = np.asarray(ob_in_cam)
    if ob_in_cam.shape != (4, 4) or (not np.isfinite(ob_in_cam).all()):
        return False
    box = project_pose_bbox(K, ob_in_cam, bounds, img_wh)
    return box is not None

class KnownObjectPoseSAM3Node(Node):
    def __init__(self) -> None:
        super().__init__("known_object_pose_sam3_node")

        ensure_dir(OUTPUT_DIR)
        ensure_dir(DEBUG_DIR)

        self.bridge = CvBridge()
        self.lock = threading.Lock()

        self.color: Optional[np.ndarray] = None
        self.depth: Optional[np.ndarray] = None
        self.mask: Optional[np.ndarray] = None
        self.K: Optional[np.ndarray] = None
        self.frame_id: str = ""
        self.color_seq = 0
        self.depth_seq = 0
        self.mask_seq = 0
        self.last_register_mask_seq = -1

        self.initialized = False
        self.pose: Optional[np.ndarray] = None
        self.frame_count = 0
        self._last_wait_log = 0.0
        self.last_mode = "INIT"

        self.get_logger().info(f"Loading mesh: {MESH_FILE}")
        self.mesh = trimesh.load(MESH_FILE, force="mesh")

        scorer = ScorePredictor()
        refiner = PoseRefinePredictor()
        self.est = FoundationPose(
            model_pts=self.mesh.vertices,
            model_normals=None,
            mesh=self.mesh,
            scorer=scorer,
            refiner=refiner,
            debug_dir=DEBUG_DIR,
            debug=0,
        )

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.create_subscription(Image, COLOR_TOPIC, self.color_cb, sensor_qos)
        self.create_subscription(Image, DEPTH_TOPIC, self.depth_cb, sensor_qos)
        self.create_subscription(CameraInfo, INFO_TOPIC, self.info_cb, sensor_qos)
        self.create_subscription(Image, MASK_TOPIC, self.mask_cb, sensor_qos)

        self.vis_pub = self.create_publisher(Image, VIS_TOPIC, 1)
        self.status_pub = self.create_publisher(String, STATUS_TOPIC, 1)

        self.timer = self.create_timer(1.0 / PROCESS_HZ, self.process_once)
        self.get_logger().info("KnownObjectPoseSAM3Node started (recenter mode).")

    def color_cb(self, msg: Image) -> None:
        try:
            img = to_bgr_image(msg, self.bridge)
            with self.lock:
                self.color = img
                self.frame_id = msg.header.frame_id
                self.color_seq += 1
        except Exception as e:
            self.get_logger().error(f"color_cb error: {e}")

    def depth_cb(self, msg: Image) -> None:
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
            with self.lock:
                self.depth = np.asarray(img)
                self.depth_seq += 1
        except Exception as e:
            self.get_logger().error(f"depth_cb error: {e}")

    def info_cb(self, msg: CameraInfo) -> None:
        K = np.array(msg.k, dtype=np.float32).reshape(3, 3)
        with self.lock:
            self.K = K

    def mask_cb(self, msg: Image) -> None:
        try:
            m = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
            m = np.asarray(m)
            if m.ndim == 3:
                if m.shape[2] >= 3:
                    m = cv2.cvtColor(m[:, :, :3], cv2.COLOR_BGR2GRAY)
                else:
                    m = m[:, :, 0]
            m = (m > 0).astype(np.uint8) * 255
            with self.lock:
                self.mask = m
                self.mask_seq += 1
        except Exception as e:
            self.get_logger().error(f"mask_cb error: {e}")

    def _mask_ok(self, mask: np.ndarray) -> bool:
        return mask is not None and int((mask > 0).sum()) >= MIN_MASK_PIXELS

    def _publish_outputs(self, frame_id: str, vis: np.ndarray) -> None:
        try:
            vis_msg = self.bridge.cv2_to_imgmsg(vis, encoding="bgr8")
            vis_msg.header.frame_id = frame_id
            self.vis_pub.publish(vis_msg)
        except Exception as e:
            self.get_logger().warn(f"publish vis failed: {e}")

        if self.pose is not None and self.frame_count % STATUS_EVERY_N == 0:
            try:
                t = self.pose[:3, 3]
                s = String()
                s.data = f"mode={self.last_mode}, frame={self.frame_count}, x={t[0]:.4f}, y={t[1]:.4f}, z={t[2]:.4f}"
                self.status_pub.publish(s)
            except Exception as e:
                self.get_logger().warn(f"publish status failed: {e}")

        if self.pose is not None and self.frame_count % SAVE_EVERY_N == 0:
            try:
                save_pose_json(self.pose, frame_id, os.path.join(OUTPUT_DIR, "pose_latest.json"))
                cv2.imwrite(os.path.join(OUTPUT_DIR, "vis_latest.jpg"), vis)
            except Exception as e:
                self.get_logger().warn(f"save outputs failed: {e}")

    def _register_with_mask(self, rgb: np.ndarray, depth: np.ndarray, K: np.ndarray, mask: np.ndarray, mask_seq: int) -> bool:
        pose = self.est.register(K=K, rgb=rgb, depth=depth, ob_mask=mask, iteration=REGISTER_ITER)
        if pose is None or (not np.isfinite(pose).all()):
            return False
        self.pose = pose
        self.initialized = True
        self.last_register_mask_seq = mask_seq
        self.last_mode = "REG"
        return True

    def process_once(self) -> None:
        with self.lock:
            ready = self.color is not None and self.depth is not None and self.K is not None
            if not ready:
                now = time.time()
                if now - self._last_wait_log > 2.0:
                    self.get_logger().info("Waiting for color/depth/K...")
                    self._last_wait_log = now
                return
            color = self.color.copy()
            depth = self.depth.copy()
            K = self.K.copy()
            raw_mask = None if self.mask is None else self.mask.copy()
            frame_id = self.frame_id
            mask_seq = self.mask_seq

        K = np.ascontiguousarray(K.astype(np.float32))
        depth = preprocess_depth(depth)
        if np.count_nonzero(depth > 0) == 0:
            return

        # Strictly use the raw SAM3 mask directly:
        # no erosion, no largest-component cleanup, no depth-band refinement.
        mask = None
        if raw_mask is not None and self._mask_ok(raw_mask):
            mask = (raw_mask > 0).astype(np.uint8) * 255

        rgb = np.ascontiguousarray(color[..., ::-1])
        have_mask = mask is not None
        new_mask_available = have_mask and mask_seq != self.last_register_mask_seq

        try:
            if not self.initialized:
                if not new_mask_available:
                    now = time.time()
                    if now - self._last_wait_log > 1.0:
                        self.get_logger().info("Waiting for a fresh valid mask for initial register()...")
                        self._last_wait_log = now
                    return
                if not self._register_with_mask(rgb, depth, K, mask, mask_seq):
                    self.get_logger().warn("Initial register failed.")
                    return
            else:
                pose = self.est.track_one(rgb=rgb, depth=depth, K=K, iteration=TRACK_ITER)
                if pose is None or (not np.isfinite(pose).all()):
                    if new_mask_available and self._register_with_mask(rgb, depth, K, mask, mask_seq):
                        self.get_logger().warn("Track failed, recovered by register().")
                    else:
                        self.get_logger().warn("Track failed; clearing state.")
                        self.initialized = False
                        self.pose = None
                        return
                else:
                    self.pose = pose
                    self.last_mode = "TRK"

                # periodic consistency check against latest mask
                should_check = have_mask and ((self.frame_count % CHECK_EVERY) == 0)
                should_force = have_mask and ((self.frame_count % FORCE_REINIT_EVERY) == 0) and new_mask_available
                recenter_needed = False
                pose_box = None
                mask_box = None
                center_err = 0.0
                iou = 1.0
                if should_check or should_force:
                    pose_box = project_pose_bbox(K, self.pose, self.mesh.bounding_box.bounds, (color.shape[1], color.shape[0]))
                    mask_box = expand_bbox(mask_bbox(mask), (color.shape[1], color.shape[0]), MASK_BBOX_MARGIN) if (have_mask and mask_bbox(mask) is not None) else None
                    if pose_box is not None and mask_box is not None:
                        c1 = bbox_center(pose_box)
                        c2 = bbox_center(mask_box)
                        center_err = float(np.hypot(c1[0]-c2[0], c1[1]-c2[1]))
                        iou = bbox_iou(pose_box, mask_box)
                        if center_err > CENTER_ERR_TH or iou < IOU_TH:
                            recenter_needed = True
                    elif should_force and new_mask_available:
                        recenter_needed = True

                if recenter_needed and new_mask_available:
                    ok = self._register_with_mask(rgb, depth, K, mask, mask_seq)
                    if ok:
                        self.get_logger().info(f"Recenter via register(): center_err={center_err:.1f}, iou={iou:.2f}")

            vis = color.copy()
            if have_mask:
                mb0 = mask_bbox(mask)
                if mb0 is not None:
                    x1, y1, x2, y2 = expand_bbox(mb0, (color.shape[1], color.shape[0]), MASK_BBOX_MARGIN)
                    cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 255, 255), 2)

            pose_box = project_pose_bbox(K, self.pose, self.mesh.bounding_box.bounds, (color.shape[1], color.shape[0])) if self.pose is not None else None
            if pose_box is not None:
                x1, y1, x2, y2 = pose_box
                cv2.rectangle(vis, (x1, y1), (x2, y2), (255, 128, 0), 2)

            # Visualization must never break tracking state.
            if self.pose is not None and pose_is_drawable(K, self.pose, self.mesh.bounding_box.bounds, (color.shape[1], color.shape[0])):
                try:
                    vis = draw_posed_3d_box(K=K, img=vis, ob_in_cam=self.pose, bbox=self.mesh.bounding_box.bounds)
                except Exception as e:
                    self.get_logger().warn(f"draw_posed_3d_box skipped: {e}")
                try:
                    vis = draw_xyz_axis(color=vis, ob_in_cam=self.pose, scale=AXIS_SCALE, K=K, thickness=3, transparency=0, is_input_rgb=False)
                except Exception as e:
                    self.get_logger().warn(f"draw_xyz_axis skipped: {e}")
            cv2.putText(vis, self.last_mode, (25, 55), cv2.FONT_HERSHEY_SIMPLEX, 1.7, (255, 0, 0), 4, cv2.LINE_AA)

            self._publish_outputs(frame_id, vis)
            self.frame_count += 1

        except Exception as e:
            self.get_logger().error(f"process_once error: {e}")
            # Only estimator failures should reset tracking. Visualization failures are handled above.
            self.initialized = False
            self.pose = None


def main() -> None:
    rclpy.init()
    node = KnownObjectPoseSAM3Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()