from __future__ import annotations

import json
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, Quaternion
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from rm_ros_interfaces.msg import PerceptionObject, PerceptionScene
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

from . import depth_fusion, depth_refine, lesion_frame, stl_constraints
from .geometry3d import robust_mask_stats
from .intrinsics import Intrinsics
from .segmenter import PhantomLesionSegmenter, PhantomMaterialSegmenter


CLASS_NAMES = ("liver", "kidney", "gallbladder", "bowel", "omentum", "vessel", "lesion")

# The detector weights live at the workspace root, outside this package. This is
# only a fallback: yolo_weights overrides it, and a missing file is reported with
# the path it tried.
DEFAULT_YOLO_WEIGHTS = Path(__file__).resolve().parents[4] / "models" / "best.pt"

MASK_COLORS = {
    "liver": (40, 80, 220), "kidney": (180, 80, 200),
    "gallbladder": (40, 220, 40), "bowel": (40, 180, 240),
    "omentum": (0, 220, 220), "vessel": (220, 40, 40), "lesion": (0, 0, 255),
}


def mask_quality(mask: np.ndarray, valid_depth_ratio: float) -> float:
    area = int(np.count_nonzero(mask))
    if area == 0:
        return 0.0
    contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return 0.0
    contour = max(contours, key=cv2.contourArea)
    x, y, width, height = cv2.boundingRect(contour)
    fill = float(cv2.contourArea(contour)) / max(1, width * height)
    perimeter = float(cv2.arcLength(contour, True))
    circularity = 4.0 * np.pi * cv2.contourArea(contour) / max(perimeter * perimeter, 1.0)
    shape_quality = float(np.clip(0.5 * fill + 0.5 * min(circularity, 1.0), 0.0, 1.0))
    return float(np.clip(shape_quality * valid_depth_ratio, 0.0, 1.0))


def draw_lesion_annotation(
    image: np.ndarray,
    mask: np.ndarray,
    center_px: tuple[int, int],
    position_camera: np.ndarray | None,
    cut_plan: dict[str, object] | None = None,
    intr: Intrinsics | None = None,
) -> None:
    contours, _ = cv2.findContours(
        mask.astype(np.uint8) * 255, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE
    )
    if not contours:
        return

    cv2.drawContours(image, contours, -1, (255, 255, 255), 4, cv2.LINE_AA)
    cv2.drawContours(image, contours, -1, (0, 0, 255), 2, cv2.LINE_AA)
    radius = max(4, int(round(np.sqrt(np.count_nonzero(mask) / np.pi))))
    cv2.circle(image, center_px, radius, (255, 255, 255), 4, cv2.LINE_AA)
    cv2.circle(image, center_px, radius, (0, 0, 255), 2, cv2.LINE_AA)
    cv2.drawMarker(image, center_px, (255, 255, 255), cv2.MARKER_CROSS, 20, 4, cv2.LINE_AA)
    cv2.drawMarker(image, center_px, (0, 0, 255), cv2.MARKER_CROSS, 20, 2, cv2.LINE_AA)

    lines = [f"LESION px=({center_px[0]},{center_px[1]})"]
    if position_camera is not None:
        xyz_mm = np.asarray(position_camera, dtype=np.float64) * 1000.0
        lines.append(f"camera XYZ=({xyz_mm[0]:.0f},{xyz_mm[1]:.0f},{xyz_mm[2]:.0f}) mm")
    if cut_plan is not None and intr is not None:
        target_px = project_camera_point(np.asarray(cut_plan["cut_target_camera_m"]), intr)
        if target_px is not None:
            cv2.drawMarker(image, target_px, (0, 255, 255), cv2.MARKER_TILTED_CROSS, 18, 2, cv2.LINE_AA)
            cv2.line(image, center_px, target_px, (0, 255, 255), 1, cv2.LINE_AA)
        lines.append(f"apex {float(cut_plan['apex_height_mm']):.1f} mm above plane")
        major, minor = cut_plan["footprint_extent_major_minor_mm"]
        lines.append(f"cut {major:.0f} x {minor:.0f} mm, yaw {float(cut_plan['yaw_in_local_xy_deg']):.0f} deg")

    x, y, _, _ = cv2.boundingRect(max(contours, key=cv2.contourArea))
    font = cv2.FONT_HERSHEY_SIMPLEX
    scale = 0.55
    thickness = 2
    sizes = [cv2.getTextSize(line, font, scale, thickness)[0] for line in lines]
    text_width = max(size[0] for size in sizes)
    text_height = sum(size[1] + 7 for size in sizes)
    image_height, image_width = image.shape[:2]
    text_x = min(max(4, x), max(4, image_width - text_width - 8))
    text_y = y - text_height - 8
    if text_y < 4:
        text_y = min(image_height - text_height - 4, y + 24)
    cv2.rectangle(
        image,
        (text_x - 4, text_y - 4),
        (text_x + text_width + 4, text_y + text_height),
        (0, 0, 0),
        cv2.FILLED,
    )
    baseline = text_y
    for line, (width, height) in zip(lines, sizes):
        baseline += height + 5
        cv2.putText(image, line, (text_x, baseline), font, scale, (255, 255, 255), thickness, cv2.LINE_AA)


def project_camera_point(point_camera: np.ndarray, intr: Intrinsics) -> tuple[int, int] | None:
    z = float(point_camera[2])
    if not np.isfinite(z) or z <= 1e-6:
        return None
    u = float(point_camera[0]) * intr.fx / z + intr.cx
    v = float(point_camera[1]) * intr.fy / z + intr.cy
    if not np.isfinite(u) or not np.isfinite(v):
        return None
    return int(round(u)), int(round(v))


def quaternion_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    norm = np.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-12:
        raise ValueError("TF contains an invalid zero quaternion")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


class D405PerceptionNode(Node):
    def __init__(self) -> None:
        super().__init__("d405_perception")
        self.declare_parameter("color_topic", "/camera/camera/color/image_raw")
        self.declare_parameter("depth_topic", "/camera/camera/aligned_depth_to_color/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera/color/camera_info")
        self.declare_parameter("target_frame", "world")
        self.declare_parameter("camera_extrinsics_file", "")
        self.declare_parameter("camera_extrinsics_arm", "left")
        self.declare_parameter("material_profile", "painted")
        self.declare_parameter("lesion_profile", "material")
        self.declare_parameter("min_depth_m", 0.03)
        self.declare_parameter("max_depth_m", 0.70)
        self.declare_parameter("obstacle_margin_m", 0.015)
        self.declare_parameter("obstacle_min_extent_m", 0.04)
        self.declare_parameter("min_valid_depth_ratio", 0.15)
        self.declare_parameter("sync_slop_s", 0.08)
        self.declare_parameter("sync_queue_size", 10)
        self.declare_parameter("rgb_only", False)
        # Depth refinement and temporal fusion.
        self.declare_parameter("use_depth_refine", False)
        self.declare_parameter("depth_fusion_frames", 1)
        self.declare_parameter("depth_fusion_min_valid_ratio", 0.35)
        self.declare_parameter("depth_fusion_max_mad_m", 0.015)
        self.declare_parameter("depth_smooth_sigma_mm", 0.0)
        self.declare_parameter("depth_smooth_sigma_space_px", 5.0)
        # Segmentation backend.
        self.declare_parameter("segmenter_backend", "material")
        self.declare_parameter("yolo_weights", "")
        self.declare_parameter("yolo_conf", 0.25)
        self.declare_parameter("yolo_imgsz", 640)
        self.declare_parameter("yolo_device", "cpu")
        # Lesion local frame and cut plan.
        self.declare_parameter("lesion_frame_enable", True)
        self.declare_parameter("lesion_frame_hz", 2.0)
        self.declare_parameter("lesion_ransac_threshold_m", 0.0025)
        self.declare_parameter("lesion_ransac_iterations", 250)
        self.declare_parameter("lesion_apex_percentile", 97.0)
        self.declare_parameter("lesion_approach_height_m", 0.015)
        self.declare_parameter("lesion_cut_depth_m", 0.001)
        self.declare_parameter("lesion_voxel_size_m", 0.0015)
        self.declare_parameter("lesion_min_points", 200)
        # STL geometry prior.
        self.declare_parameter("stl_file", "")
        self.declare_parameter("stl_pose_file", "")
        self.declare_parameter("stl_scale", 0.001)

        self.segmenter = None
        self.lesion_segmenter = None
        self.stl_mask = None
        self.obstacle_update_threshold_m = 0.005
        self.obstacle_geometry_revision = 0
        self._last_obstacle_bounds = {}
        self._last_lesion_frame_s = 0.0
        self._last_lesion_status = ""
        self.read_parameters()

        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.scene_pub = self.create_publisher(PerceptionScene, "/perception/scene", 10)
        self.overlay_pub = self.create_publisher(Image, "/perception/overlay", 2)
        self.mask_pubs = {
            name: self.create_publisher(Image, f"/perception/masks/{name}", 2)
            for name in CLASS_NAMES
        }

        qos = rclpy.qos.qos_profile_sensor_data
        color_sub = Subscriber(
            self, Image, str(self.get_parameter("color_topic").value), qos_profile=qos
        )
        if self.rgb_only:
            self.color_subscription = self.create_subscription(
                Image,
                str(self.get_parameter("color_topic").value),
                self.process_rgb_frame,
                qos,
            )
        else:
            depth_sub = Subscriber(
                self, Image, str(self.get_parameter("depth_topic").value), qos_profile=qos
            )
            info_sub = Subscriber(
                self, CameraInfo, str(self.get_parameter("camera_info_topic").value), qos_profile=qos
            )
            self.sync = ApproximateTimeSynchronizer(
                [color_sub, depth_sub, info_sub],
                queue_size=int(self.get_parameter("sync_queue_size").value),
                slop=float(self.get_parameter("sync_slop_s").value),
            )
            self.sync.registerCallback(self.process_frame)
        self.get_logger().info(
            f"Perception ready: color={self.get_parameter('color_topic').value}, "
            f"mode={'rgb-only' if self.rgb_only else 'rgbd'}, "
            f"depth={self.get_parameter('depth_topic').value}, target_frame={self.target_frame}, "
            f"material_profile={self.material_profile}, "
            f"lesion_profile={self.lesion_profile}, backend={self.segmenter_backend}, "
            f"depth_refine={self.use_depth_refine}, depth_fusion_frames={self.depth_fusion_frames}, "
            f"lesion_frame={self.lesion_frame_enable}, stl_prior={self.stl_mask is not None}"
        )
        if self.depth_fusion_frames > 1:
            self.get_logger().warn(
                f"depth_fusion_frames={self.depth_fusion_frames}: the fused depth lags the color "
                "frame by up to that many frames. Keep the phantom still, or set it back to 1."
            )

    def read_parameters(self) -> None:
        """Derive every cached setting from the parameters.

        All of the node's configuration flows through here, so the cached
        attributes can never drift from the parameters they came from.
        """
        self.material_profile = str(self.get_parameter("material_profile").value)
        self.lesion_profile = str(self.get_parameter("lesion_profile").value)
        self.segmenter_backend = str(self.get_parameter("segmenter_backend").value)
        self.target_frame = str(self.get_parameter("target_frame").value)
        self.camera_extrinsics_arm = str(self.get_parameter("camera_extrinsics_arm").value)
        self.rgb_only = bool(self.get_parameter("rgb_only").value)
        self.min_depth_m = float(self.get_parameter("min_depth_m").value)
        self.max_depth_m = float(self.get_parameter("max_depth_m").value)
        self.min_valid_depth_ratio = float(self.get_parameter("min_valid_depth_ratio").value)

        self.obstacle_margin_m = float(self.get_parameter("obstacle_margin_m").value)
        self.obstacle_min_extent_m = float(self.get_parameter("obstacle_min_extent_m").value)
        if (
            not np.isfinite(self.obstacle_margin_m)
            or not np.isfinite(self.obstacle_min_extent_m)
            or self.obstacle_margin_m < 0.0
            or self.obstacle_min_extent_m <= 0.0
        ):
            raise ValueError("obstacle geometry margin and minimum extent must be nonnegative/positive")

        self.use_depth_refine = bool(self.get_parameter("use_depth_refine").value)
        self.depth_fusion_frames = max(1, int(self.get_parameter("depth_fusion_frames").value))
        self.depth_fusion_min_valid_ratio = float(self.get_parameter("depth_fusion_min_valid_ratio").value)
        self.depth_fusion_max_mad_m = float(self.get_parameter("depth_fusion_max_mad_m").value)
        self.depth_smooth_sigma_mm = float(self.get_parameter("depth_smooth_sigma_mm").value)
        self.depth_smooth_sigma_space_px = float(self.get_parameter("depth_smooth_sigma_space_px").value)
        # A short window is the point: the fused depth is only meaningful while
        # the buffered frames still describe the same scene.
        self.depth_buffer: deque[np.ndarray] = deque(maxlen=self.depth_fusion_frames)

        self.lesion_frame_enable = bool(self.get_parameter("lesion_frame_enable").value)
        lesion_frame_hz = float(self.get_parameter("lesion_frame_hz").value)
        self.lesion_frame_period_s = 1.0 / lesion_frame_hz if lesion_frame_hz > 0.0 else 0.0
        self.lesion_frame_params = {
            "ransac_threshold_m": float(self.get_parameter("lesion_ransac_threshold_m").value),
            "ransac_iterations": int(self.get_parameter("lesion_ransac_iterations").value),
            "apex_percentile": float(self.get_parameter("lesion_apex_percentile").value),
            "approach_height_m": float(self.get_parameter("lesion_approach_height_m").value),
            "cut_depth_m": float(self.get_parameter("lesion_cut_depth_m").value),
            "voxel_size_m": float(self.get_parameter("lesion_voxel_size_m").value),
            "min_points": int(self.get_parameter("lesion_min_points").value),
        }

        self.stl_scale = float(self.get_parameter("stl_scale").value)
        self.camera_extrinsics = self.load_camera_extrinsics(
            str(self.get_parameter("camera_extrinsics_file").value)
        )
        self.build_segmenter()
        self.stl_mask = self.load_stl_prior()

    def build_segmenter(self) -> None:
        """Select the segmentation backend. Only the YOLO path needs ultralytics.

        Every input is read from the parameters rather than from cached
        attributes, so this stays correct if it is ever called again after a
        parameter change.
        """
        backend = str(self.get_parameter("segmenter_backend").value)
        material_profile = str(self.get_parameter("material_profile").value)
        lesion_profile = str(self.get_parameter("lesion_profile").value)
        if backend == "yolo":
            from .yolo_segmenter import YoloSegmenter

            weights = str(self.get_parameter("yolo_weights").value) or str(DEFAULT_YOLO_WEIGHTS)
            if not Path(weights).is_file():
                raise RuntimeError(
                    f"segmenter_backend:=yolo needs weights at '{weights}'. Set yolo_weights, "
                    "or run with segmenter_backend:=material."
                )
            self.segmenter = YoloSegmenter(
                weights,
                conf=float(self.get_parameter("yolo_conf").value),
                imgsz=int(self.get_parameter("yolo_imgsz").value),
                device=str(self.get_parameter("yolo_device").value),
            )
            self.lesion_segmenter = None
        elif backend == "material":
            self.segmenter = PhantomMaterialSegmenter(profile=material_profile)
            self.lesion_segmenter = (
                None if lesion_profile == "material" else PhantomLesionSegmenter(lesion_profile)
            )
        else:
            raise ValueError(
                f"Unknown segmenter_backend: {backend!r}; expected 'material' or 'yolo'"
            )

    def load_stl_prior(self) -> np.ndarray | None:
        """Project the STL into the image once, if both files are configured.

        Both are required: an STL without a pose in the camera frame cannot be
        projected, and guessing one would silently constrain masks to the wrong
        region.
        """
        stl_file = str(self.get_parameter("stl_file").value)
        pose_file = str(self.get_parameter("stl_pose_file").value)
        if not stl_file and not pose_file:
            return None
        if not stl_file or not pose_file:
            self.get_logger().error(
                "stl_file and stl_pose_file must both be set; ignoring the STL prior"
            )
            return None
        try:
            with Path(pose_file).expanduser().open("r", encoding="utf-8") as stream:
                document = json.load(stream)
            matrix = np.asarray(document.get("matrix"), dtype=np.float64)
            if matrix.shape != (4, 4) or not np.all(np.isfinite(matrix)):
                raise ValueError("matrix must be a finite 4x4 transform")
            if document.get("units") not in (None, "meters"):
                raise ValueError("units must be 'meters'")
            width = int(document.get("width", 0))
            height = int(document.get("height", 0))
            if width <= 0 or height <= 0:
                raise ValueError("width and height must be positive")
            fx = float(document["fx"])
            fy = float(document["fy"])
            cx = float(document["cx"])
            cy = float(document["cy"])
            intr = Intrinsics(fx=fx, fy=fy, cx=cx, cy=cy)
            prior = stl_constraints.stl_projected_mask(
                str(Path(stl_file).expanduser()),
                intr,
                matrix,
                (height, width),
                stl_scale=self.stl_scale,
            )
        except (OSError, ValueError, TypeError, KeyError, AttributeError) as exc:
            self.get_logger().error(f"Invalid STL pose file '{pose_file}': {exc}")
            return None
        if not np.any(prior):
            self.get_logger().warn("STL prior projected to an empty mask; ignoring it")
            return None
        self.get_logger().info(
            f"STL prior from {stl_file} covers {int(np.count_nonzero(prior))} px at {width}x{height}"
        )
        return prior

    @staticmethod
    def set_point(target: Point, values: np.ndarray) -> None:
        target.x, target.y, target.z = (float(v) for v in values)

    @staticmethod
    def set_quaternion(target: Quaternion, values: np.ndarray) -> None:
        target.x, target.y, target.z, target.w = (float(v) for v in values)

    def lookup_camera_to_target(self, camera_frame: str, stamp) -> tuple[np.ndarray | None, str]:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                camera_frame,
                Time.from_msg(stamp),
                timeout=Duration(seconds=0.05),
            )
        except TransformException as exc:
            if self.camera_extrinsics is not None:
                source_frame, matrix = self.camera_extrinsics
                if source_frame == camera_frame:
                    return matrix[:3, :], ""
            return None, str(exc)
        t = transform.transform.translation
        q = transform.transform.rotation
        matrix = quaternion_matrix(q.x, q.y, q.z, q.w)
        return np.column_stack((matrix, np.array([t.x, t.y, t.z]))), ""

    def load_camera_extrinsics(self, filename: str) -> tuple[str, np.ndarray] | None:
        if not filename:
            return None
        try:
            with Path(filename).expanduser().open("r", encoding="utf-8") as stream:
                document = json.load(stream)
            if document.get("target_frame") != self.target_frame:
                raise ValueError(
                    f"target_frame is {document.get('target_frame')!r}, expected {self.target_frame!r}"
                )
            if document.get("units") != "meters":
                raise ValueError("units must be 'meters'")
            source_frame = document.get("source_frame")
            if document.get("format") == "rm_dual_robot_checkerboard_v1":
                arms = document.get("arms")
                arm_result = arms.get(self.camera_extrinsics_arm) if isinstance(arms, dict) else None
                if not isinstance(arm_result, dict):
                    raise ValueError(
                        f"calibration for arm {self.camera_extrinsics_arm!r} is missing"
                    )
                matrix_value = arm_result.get("matrix")
            else:
                matrix_value = document.get("matrix")
            matrix = np.asarray(matrix_value, dtype=np.float64)
            if not isinstance(source_frame, str) or not source_frame:
                raise ValueError("source_frame is missing")
            if matrix.shape != (4, 4) or not np.all(np.isfinite(matrix)):
                raise ValueError("matrix must be a finite 4x4 transform")
            if not np.allclose(matrix[3], (0.0, 0.0, 0.0, 1.0), atol=1e-6):
                raise ValueError("matrix must have homogeneous bottom row [0, 0, 0, 1]")
        except (OSError, ValueError, TypeError, AttributeError) as exc:
            self.get_logger().error(f"Invalid camera extrinsics file '{filename}': {exc}")
            return None
        self.get_logger().info(
            f"Loaded {self.camera_extrinsics_arm} camera extrinsics: "
            f"{self.target_frame} <- {source_frame} from {filename}"
        )
        return source_frame, matrix

    def decode_intrinsics(self, info_msg: CameraInfo, color_shape: tuple[int, int]) -> Intrinsics:
        if info_msg.width != color_shape[1] or info_msg.height != color_shape[0]:
            raise ValueError("CameraInfo dimensions do not match the RGB image")
        return Intrinsics(
            fx=float(info_msg.k[0]),
            fy=float(info_msg.k[4]),
            cx=float(info_msg.k[2]),
            cy=float(info_msg.k[5]),
        )

    def decode_depth(self, depth_msg: Image, color_shape: tuple[int, int]) -> np.ndarray:
        depth_raw = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
        if depth_raw.shape[:2] != color_shape:
            raise ValueError("Depth image must be aligned to the color image and have matching dimensions")
        if depth_raw.dtype == np.uint16:
            depth_m = depth_raw.astype(np.float32) * 0.001
        else:
            depth_m = depth_raw.astype(np.float32)
        depth_m[~np.isfinite(depth_m)] = 0.0
        return depth_m

    def fuse_depth(self, depth_m: np.ndarray) -> np.ndarray:
        """Median-fuse the buffered depth frames and optionally smooth the result.

        With depth_fusion_frames == 1 this is the identity, so the single-frame
        path keeps behaving exactly as it did before fusion existed.
        """
        if self.depth_fusion_frames <= 1:
            self.depth_buffer.clear()
            return depth_m
        self.depth_buffer.append(depth_m)
        fused = depth_fusion.fuse_depth_frames(
            list(self.depth_buffer),
            min_valid_ratio=self.depth_fusion_min_valid_ratio,
            max_mad_m=self.depth_fusion_max_mad_m,
        )
        if fused is None:
            return depth_m
        if self.depth_smooth_sigma_mm > 0.0:
            fused = depth_fusion.smooth_depth_bilateral(
                fused, self.depth_smooth_sigma_mm, self.depth_smooth_sigma_space_px
            )
        return fused

    def lesion_frame_due(self) -> bool:
        """Rate-limit the frame fit: RANSAC and voxelising are the costly stages."""
        if self.lesion_frame_period_s <= 0.0:
            return True
        now = time.monotonic()
        if now - self._last_lesion_frame_s < self.lesion_frame_period_s:
            return False
        self._last_lesion_frame_s = now
        return True

    def note_lesion_status(self, message: str) -> None:
        """Log at most one line per distinct status, so a steady state stays quiet."""
        if message != self._last_lesion_status:
            self._last_lesion_status = message
            self.get_logger().info(f"Lesion local frame: {message}")

    def process_frame(self, color_msg: Image, depth_msg: Image, info_msg: CameraInfo) -> None:
        self.process(color_msg, depth_msg, info_msg)

    def process_rgb_frame(self, color_msg: Image) -> None:
        self.process(color_msg, None, None)

    def process(self, color_msg: Image, depth_msg: Image | None, info_msg: CameraInfo | None) -> None:
        """Run one frame. depth_msg is None on the rgb-only path.

        Both paths share this body so the YOLO backend, the new statistics and
        the lesion frame are available with or without depth; the depth-derived
        fields are simply left invalid.
        """
        has_depth = depth_msg is not None and info_msg is not None
        label = "synchronized RGB-D" if has_depth else "RGB"
        try:
            color = self.bridge.imgmsg_to_cv2(color_msg, desired_encoding="bgr8")
            intr = self.decode_intrinsics(info_msg, color.shape[:2]) if has_depth else None
            depth_m = self.fuse_depth(self.decode_depth(depth_msg, color.shape[:2])) if has_depth else None

            masks = self.segmenter.predict_all(color)
            if self.lesion_segmenter is not None:
                lesion_masks = self.lesion_segmenter.predict(color)
                lesion = lesion_masks[0] if lesion_masks else np.zeros(color.shape[:2], dtype=bool)
                masks["lesion"] = lesion
                liver = masks.get("liver")
                if liver is not None:
                    # The dedicated lesion segmenter overlaps the liver, so keep
                    # the two classes disjoint rather than double-counting.
                    masks["liver"] = np.asarray(liver, dtype=bool) & ~lesion

            refined_ratios: dict[str, float] = {}
            if self.use_depth_refine and has_depth:
                before = {
                    name: int(np.count_nonzero(np.asarray(mask, dtype=bool)))
                    for name, mask in masks.items()
                }
                masks = depth_refine.refine_all_masks_by_depth(masks, depth_m)
                # Measured here rather than after the STL stage, so the ratio
                # reports what depth refinement alone did.
                for name, mask in masks.items():
                    if before.get(name, 0) > 0:
                        refined_ratios[name] = float(np.count_nonzero(mask) / before[name])
            if self.stl_mask is not None:
                for name, mask in masks.items():
                    masks[name] = stl_constraints.apply_stl_constraint(mask, self.stl_mask)

            camera_frame = (
                (info_msg.header.frame_id or color_msg.header.frame_id) if has_depth else color_msg.header.frame_id
            )
            t_target_camera = self.lookup_camera_to_target(camera_frame, color_msg.header.stamp) if has_depth else (None, "")
            transform_error = t_target_camera[1]

            scene = PerceptionScene()
            scene.header = color_msg.header
            scene.valid = True
            scene.transform_valid = t_target_camera[0] is not None
            scene.obstacles_valid = scene.transform_valid
            # Without a transform the scene is published in the camera frame, so
            # name that frame rather than inheriting the color image's default.
            scene.header.frame_id = self.target_frame if scene.transform_valid else camera_frame
            if not has_depth:
                scene.status = "rgb-only: depth unavailable"
                scene.obstacles_status = "depth unavailable"
            else:
                scene.status = "ok" if scene.transform_valid else f"camera-frame only: {transform_error}"
            missing_obstacle_geometry = []
            obstacle_bounds = {}

            overlay = color.copy()
            lesion_mask = None
            lesion_center_px = None
            lesion_position_camera = None
            lesion_item = None
            for name in CLASS_NAMES:
                raw_mask = masks.get(name)
                mask = np.zeros(color.shape[:2], dtype=bool) if raw_mask is None else np.asarray(raw_mask, dtype=bool)
                if mask.shape != color.shape[:2]:
                    raise ValueError(f"Segmenter mask '{name}' dimensions do not match RGB image")
                mask_msg = self.bridge.cv2_to_imgmsg(mask.astype(np.uint8) * 255, encoding="mono8")
                mask_msg.header = color_msg.header
                self.mask_pubs[name].publish(mask_msg)
                if np.any(mask):
                    overlay[mask] = (0.55 * overlay[mask] + 0.45 * np.asarray(MASK_COLORS[name])).astype(np.uint8)

                item = PerceptionObject()
                item.class_name = name
                item.detected = bool(np.any(mask))
                item.mask_pixels = int(np.count_nonzero(mask))
                item.depth_refined_ratio = refined_ratios.get(name, 0.0)
                if name == "lesion" and item.detected:
                    ys, xs = np.nonzero(mask)
                    lesion_mask = mask
                    lesion_center_px = (
                        int(round(float(np.mean(xs)))),
                        int(round(float(np.mean(ys)))),
                    )
                    lesion_item = item
                if not item.detected:
                    scene.objects.append(item)
                    continue

                if has_depth:
                    self.fill_depth_fields(
                        item, name, mask, depth_m, intr, t_target_camera[0], obstacle_bounds
                    )
                    item.quality_score = mask_quality(mask, item.valid_depth_ratio)
                    if name == "lesion" and item.position_valid:
                        # With depth, the centre is the projection of the median
                        # 3D point rather than the 2D mask centroid.
                        lesion_position_camera = np.array(
                            [item.position_camera.x, item.position_camera.y, item.position_camera.z]
                        )
                        projected = project_camera_point(lesion_position_camera, intr)
                        if projected is not None:
                            lesion_center_px = projected
                    if name not in ("liver", "lesion") and not item.obstacle_geometry_valid:
                        scene.obstacles_valid = False
                        missing_obstacle_geometry.append(name)
                else:
                    item.quality_score = mask_quality(mask, 1.0)
                scene.objects.append(item)

            cut_plan = None
            if has_depth and lesion_item is not None and self.lesion_frame_enable and self.lesion_frame_due():
                cut_plan = self.fill_lesion_frame(lesion_item, lesion_mask, depth_m, intr)

            if lesion_mask is not None and lesion_center_px is not None:
                draw_lesion_annotation(
                    overlay, lesion_mask, lesion_center_px, lesion_position_camera, cut_plan, intr
                )

            if has_depth:
                scene.obstacles_status = (
                    "ok" if scene.obstacles_valid else
                    "missing world-frame obstacle geometry: " + ", ".join(sorted(set(missing_obstacle_geometry)))
                )
                if not scene.transform_valid:
                    scene.obstacles_status = "camera-to-target transform unavailable"
                if scene.obstacles_valid:
                    changed = obstacle_bounds.keys() != self._last_obstacle_bounds.keys()
                    if not changed:
                        threshold = self.obstacle_update_threshold_m
                        changed = any(
                            abs(value - self._last_obstacle_bounds[name][index]) >= threshold
                            for name, bounds in obstacle_bounds.items()
                            for index, value in enumerate(bounds)
                        )
                    if changed:
                        self.obstacle_geometry_revision += 1
                        self._last_obstacle_bounds = obstacle_bounds
            scene.obstacle_geometry_revision = self.obstacle_geometry_revision

            self.scene_pub.publish(scene)
            overlay_msg = self.bridge.cv2_to_imgmsg(overlay, encoding="bgr8")
            overlay_msg.header = color_msg.header
            self.overlay_pub.publish(overlay_msg)
        except Exception as exc:  # Keep a bad frame from terminating the perception process.
            self.get_logger().error(f"Failed to process {label} frame: {exc}")

    def fill_depth_fields(
        self,
        item: PerceptionObject,
        name: str,
        mask: np.ndarray,
        depth_m: np.ndarray,
        intr: Intrinsics,
        t_target_camera: np.ndarray | None,
        obstacle_bounds: dict,
    ) -> None:
        """Fill the depth-derived fields of one object, including the obstacle box."""
        stats = robust_mask_stats(mask, depth_m, intr, self.min_depth_m, self.max_depth_m)
        item.valid_depth_pixels = stats.valid_points
        item.valid_depth_ratio = stats.valid_ratio
        if stats.depth_median_m is not None:
            item.depth_median_m = float(stats.depth_median_m)
        if stats.depth_mad_m is not None:
            item.depth_mad_m = float(stats.depth_mad_m)
        if not stats.valid or stats.valid_ratio < self.min_valid_depth_ratio:
            return

        self.set_point(item.position_camera, stats.median_camera_m)
        item.position_valid = True
        # The centroid travels alongside the median: the two diverge when the
        # mask straddles depth layers or curves away from the camera.
        self.set_point(item.position_centroid_camera, stats.centroid_camera_m)
        if t_target_camera is None:
            return

        point_camera = stats.median_camera_m
        point_target = t_target_camera[:, :3] @ point_camera + t_target_camera[:, 3]
        self.set_point(item.position_world, point_target)
        item.world_position_valid = True

        points_camera = stats.points
        if points_camera is None or points_camera.shape[0] < 10:
            return
        if name in ("liver", "lesion"):
            return
        points_target = (t_target_camera[:, :3] @ points_camera.T).T + t_target_camera[:, 3]
        bounds_min = np.percentile(points_target, 5.0, axis=0)
        bounds_max = np.percentile(points_target, 95.0, axis=0)
        center = 0.5 * (bounds_min + bounds_max)
        extent = np.maximum(
            bounds_max - bounds_min + 2.0 * self.obstacle_margin_m,
            self.obstacle_min_extent_m,
        )
        bounds_min = center - 0.5 * extent
        bounds_max = center + 0.5 * extent
        self.set_point(item.obstacle_bounds_min_world, bounds_min)
        self.set_point(item.obstacle_bounds_max_world, bounds_max)
        item.obstacle_geometry_valid = True
        obstacle_bounds[name] = tuple(float(value) for value in (*bounds_min, *bounds_max))

    def fill_lesion_frame(
        self,
        item: PerceptionObject,
        lesion_mask: np.ndarray | None,
        depth_m: np.ndarray,
        intr: Intrinsics,
    ) -> dict[str, object] | None:
        """Fit the lesion's local frame and cut plan onto the lesion object.

        A frame that cannot be fitted leaves lesion_frame_valid false and logs
        one line, rather than raising: an unusable lesion must not cost the whole
        frame, and the rest of the scene is still valid.
        """
        if lesion_mask is None or not np.any(lesion_mask):
            self.note_lesion_status("skipped, no lesion mask")
            return None
        try:
            result, cut_plan = lesion_frame.build_local_frame_from_mask(
                lesion_mask,
                depth_m,
                intr,
                min_depth_m=self.min_depth_m,
                max_depth_m=self.max_depth_m,
                **self.lesion_frame_params,
            )
        except lesion_frame.LesionFrameUnavailable as exc:
            self.note_lesion_status(f"unavailable, {exc}")
            return None

        item.lesion_frame_valid = True
        self.set_point(item.lesion_plane_normal_camera, result.z_axis_camera)
        self.set_point(item.lesion_plane_origin_camera, result.origin_camera_m)
        self.set_point(item.lesion_apex_camera, np.asarray(cut_plan["apex_camera_m"]))
        self.set_point(item.lesion_cut_target_camera, np.asarray(cut_plan["cut_target_camera_m"]))
        self.set_point(item.lesion_approach_camera, np.asarray(cut_plan["pre_cut_camera_m"]))
        self.set_quaternion(
            item.lesion_local_orientation_camera,
            lesion_frame.rotation_to_quaternion(np.asarray(cut_plan["R_tool_camera"], dtype=np.float64)),
        )
        item.lesion_height_m = float(result.height_range_m)
        item.lesion_size_x_m = float(result.size_xyz_m[0])
        item.lesion_size_y_m = float(result.size_xyz_m[1])
        item.lesion_size_z_m = float(result.size_xyz_m[2])
        item.lesion_plane_inlier_ratio = float(result.plane_inlier_ratio)
        item.lesion_yaw_local_xy_deg = float(cut_plan["yaw_in_local_xy_deg"])
        item.lesion_voxel_count = int(result.voxel_occupied)
        self.note_lesion_status(
            f"ok, apex {float(cut_plan['apex_height_mm']):.1f} mm, "
            f"plane inliers {result.plane_inlier_ratio:.2f}"
        )
        return cut_plan


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = D405PerceptionNode()
        rclpy.spin(node)
    except RuntimeError as exc:
        if node is not None:
            node.get_logger().fatal(str(exc))
        else:
            print(f"d405_perception: {exc}")
        raise
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
