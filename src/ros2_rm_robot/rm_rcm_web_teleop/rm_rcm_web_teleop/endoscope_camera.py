from __future__ import annotations

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


class EndoscopeCameraNode(Node):
    def __init__(self) -> None:
        super().__init__("endoscope_camera")
        self.declare_parameter(
            "device",
            "/dev/v4l/by-id/usb-HES-251107-K_Medsurg_20200727_110-video-index0",
        )
        self.declare_parameter("width", 800)
        self.declare_parameter("height", 600)
        self.declare_parameter("fps", 30.0)
        self.declare_parameter("frame_id", "endoscope_optical_frame")
        self.declare_parameter("image_topic", "/camera/camera/color/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera/color/camera_info")
        self.declare_parameter("publish_camera_info", True)
        self.declare_parameter("fx", 0.0)
        self.declare_parameter("fy", 0.0)
        self.declare_parameter("cx", 0.0)
        self.declare_parameter("cy", 0.0)

        self.device = str(self.get_parameter("device").value)
        self.width = int(self.get_parameter("width").value)
        self.height = int(self.get_parameter("height").value)
        self.fps = float(self.get_parameter("fps").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.publish_info = bool(self.get_parameter("publish_camera_info").value)
        self.image_pub = self.create_publisher(
            Image, str(self.get_parameter("image_topic").value), 10
        )
        self.info_pub = self.create_publisher(
            CameraInfo, str(self.get_parameter("camera_info_topic").value), 10
        )
        self.bridge = CvBridge()

        capture_target: int | str = int(self.device) if self.device.isdigit() else self.device
        self.capture = cv2.VideoCapture(capture_target, cv2.CAP_V4L2)
        if not self.capture.isOpened():
            raise RuntimeError(f"Failed to open endoscope device: {self.device}")

        self.capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        self.capture.set(cv2.CAP_PROP_FPS, self.fps)
        self.actual_width = int(self.capture.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.actual_height = int(self.capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.actual_fps = self.capture.get(cv2.CAP_PROP_FPS)
        self.camera_info = self._make_camera_info()
        self.timer = self.create_timer(1.0 / max(self.actual_fps, 1.0), self.publish_frame)
        self.get_logger().info(
            f"Opened {self.device}: {self.actual_width}x{self.actual_height} "
            f"@ {self.actual_fps:.1f} FPS, MJPG"
        )

    def _make_camera_info(self) -> CameraInfo:
        info = CameraInfo()
        info.header.frame_id = self.frame_id
        info.width = self.actual_width
        info.height = self.actual_height
        fx = float(self.get_parameter("fx").value)
        fy = float(self.get_parameter("fy").value)
        cx = float(self.get_parameter("cx").value) or self.actual_width / 2.0
        cy = float(self.get_parameter("cy").value) or self.actual_height / 2.0
        if fx > 0.0 and fy > 0.0:
            info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
            info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info

    def publish_frame(self) -> None:
        ok, frame = self.capture.read()
        if not ok or frame is None:
            self.get_logger().warning("Failed to read a frame from the endoscope")
            return
        stamp = self.get_clock().now().to_msg()
        image = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        image.header.stamp = stamp
        image.header.frame_id = self.frame_id
        self.image_pub.publish(image)
        if self.publish_info:
            self.camera_info.header = image.header
            self.info_pub.publish(self.camera_info)

    def destroy_node(self) -> bool:
        if hasattr(self, "capture"):
            self.capture.release()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = EndoscopeCameraNode()
        rclpy.spin(node)
    except (RuntimeError, ValueError) as exc:
        if node is not None:
            node.get_logger().error(str(exc))
        else:
            print(str(exc))
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
