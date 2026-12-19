#!/usr/bin/env python3
import json
import math
import os
import base64
import shutil
import threading
import time
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

from .server import clamp, multiply_quaternions, normalize_quaternion, rotate_vector
from .session_recorder import (
    CONCAT_NAME,
    ENCODE_LOG_NAME,
    FRAME_DIR_NAME,
    MIN_FRAMES_FOR_VIDEO,
    STATUS_OK,
    TRAJECTORY_NAME,
    VIDEO_NAME,
    FrameRecorder,
    build_manifest,
    encode_video,
    find_ffmpeg,
    frame_durations,
    frame_rows,
    record_encoded_pts,
    write_frames_csv,
    write_frames_txt,
    write_manifest,
    write_trajectory_json,
)


class ServoController:
    TORQUE_ENABLE = 40

    def __init__(self, settings):
        self.settings = settings
        self.lock = threading.Lock()
        self.port = None
        self.port_open = False
        self.servo = None
        self.connected = False
        self.message = "尚未连接"
        try:
            from scservo_sdk import PortHandler, scscl

            self.port = PortHandler(str(settings["port"]))
            self.servo = scscl(self.port)
            if not self.port.openPort():
                raise RuntimeError(f"无法打开串口 {settings['port']}")
            self.port_open = True
            if not self.port.setBaudRate(int(settings["baud_rate"])):
                raise RuntimeError(f"无法设置波特率 {settings['baud_rate']}")
            servo_id = int(settings["servo_id"])
            model, result, error = self.servo.ping(servo_id)
            if result != 0 or error != 0:
                raise RuntimeError(
                    f"ping 失败，型号={model}，通信结果={result}，舵机错误={error}"
                )
            result, error = self.servo.write1ByteTxRx(servo_id, self.TORQUE_ENABLE, 1)
            if result != 0 or error != 0:
                raise RuntimeError(f"力矩使能失败 result={result} error={error}")
            self.connected = True
            self.message = f"已连接：{settings['port']}，ID={servo_id}"
        except Exception as error:
            self.message = str(error)
            if self.port and self.port_open:
                try:
                    self.port.closePort()
                except Exception:
                    pass
                self.port_open = False

    def set_grip(self, action):
        if not self.connected:
            return False, self.message
        position_key = "close_position" if action == "close" else "open_position"
        target = int(self.settings[position_key])
        target = max(
            int(self.settings["min_position"]),
            min(int(self.settings["max_position"]), target),
        )
        try:
            with self.lock:
                result, error = self.servo.WritePos(
                    int(self.settings["servo_id"]),
                    target,
                    0,
                    int(self.settings["speed"]),
                )
        except Exception as error:
            self.connected = False
            self.message = str(error)
            return False, self.message
        if result != 0 or error != 0:
            self.connected = result == 0
            self.message = f"舵机命令失败 result={result} error={error}"
            return False, self.message
        return True, f"目标位置 {target} 已发送"

    def grip_reached(self, action):
        if not self.connected:
            raise RuntimeError(self.message)
        key = "close_position" if action == "close" else "open_position"
        target = max(int(self.settings["min_position"]), min(
            int(self.settings["max_position"]), int(self.settings[key])
        ))
        with self.lock:
            position, result, error = self.servo.ReadPos(int(self.settings["servo_id"]))
            moving, moving_result, moving_error = self.servo.ReadMoving(int(self.settings["servo_id"]))
        if result != 0 or error != 0 or moving_result != 0 or moving_error != 0:
            raise RuntimeError("舵机位置或运动状态读取失败")
        return not moving and abs(position - target) <= 5

    def close(self, disable_torque=True):
        if self.port is None:
            return
        try:
            if disable_torque and self.servo is not None and self.port_open:
                with self.lock:
                    self.servo.write1ByteTxRx(
                        int(self.settings["servo_id"]), self.TORQUE_ENABLE, 0
                    )
        except Exception:
            pass
        self.connected = False
        try:
            self.port.closePort()
            self.port_open = False
        except Exception:
            pass


class DualRcmWebTeleop(Node):
    SIDES = ("left", "right")
    # The preview is throttled rather than sent at sensor rate: encoding every
    # frame would compete with the operator's own picture. The resulting 66 ms
    # minimum gap also has to stay above the recorder's 1/25 s PTS grid, or two
    # frames could land on one timestamp and the frames.csv crosswalk would break.
    CAMERA_ENCODE_PERIOD = 1.0 / 15.0
    CAMERA_OVERLAY_TIMEOUT = 1.0

    def __init__(self):
        super().__init__("dual_rcm_web_teleop")
        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("port", 8765)
        self.declare_parameter("agent_enabled", False)
        self.declare_parameter("agent_max_action_hz", 2.0)
        self.declare_parameter("step_angle_deg", 2.0)
        self.declare_parameter("step_roll_deg", 2.0)
        self.declare_parameter("step_insertion_m", 0.005)
        self.declare_parameter("large_step_multiplier", 2.0)
        self.declare_parameter("camera_topic", "/camera/camera/color/image_raw")
        self.declare_parameter("camera_overlay_topic", "/perception/overlay")
        self.declare_parameter("camera_overlay_enabled", True)
        self.declare_parameter("camera_jpeg_quality", 78)
        self.declare_parameter("data_directory", "")
        self.declare_parameter("calibration_file", "")
        self._host = self.get_parameter("host").value
        self._port = int(self.get_parameter("port").value)
        self._agent_enabled = bool(self.get_parameter("agent_enabled").value)
        agent_max_action_hz = float(self.get_parameter("agent_max_action_hz").value)
        if not math.isfinite(agent_max_action_hz) or agent_max_action_hz <= 0.0:
            raise ValueError("agent_max_action_hz must be positive")
        self._agent_max_action_period = 1.0 / agent_max_action_hz
        self._step_angle = math.radians(float(self.get_parameter("step_angle_deg").value))
        self._step_roll = math.radians(float(self.get_parameter("step_roll_deg").value))
        self._step_insertion = float(self.get_parameter("step_insertion_m").value)
        self._large_step_multiplier = float(self.get_parameter("large_step_multiplier").value)
        self._motion_mode = "fine"
        self._control_mode = "rcm"
        self._camera_topic = self.get_parameter("camera_topic").value
        self._camera_overlay_topic = self.get_parameter("camera_overlay_topic").value
        self._camera_overlay_enabled = bool(self.get_parameter("camera_overlay_enabled").value)
        self._camera_jpeg_quality = int(self.get_parameter("camera_jpeg_quality").value)
        self._mode = "simulation" if self.get_parameter("use_sim_time").value else "real"
        if not 1 <= self._port <= 65535:
            raise ValueError("port must be between 1 and 65535")
        if not 0.0 < self._step_angle <= math.radians(10.0):
            raise ValueError("step_angle_deg must be in (0, 10]")
        if not 0.0 < self._step_roll <= math.radians(10.0):
            raise ValueError("step_roll_deg must be in (0, 10]")
        if not 0.0 < self._step_insertion <= 0.02:
            raise ValueError("step_insertion_m must be in (0, 0.02]")
        if not 1.0 < self._large_step_multiplier <= 5.0:
            raise ValueError("large_step_multiplier must be in (1, 5]")
        if not 1 <= self._camera_jpeg_quality <= 100:
            raise ValueError("camera_jpeg_quality must be between 1 and 100")

        self._lock = threading.Lock()
        self._camera_condition = threading.Condition()
        self._camera_bridge = CvBridge()
        # The RM65 dual launch publishes one `base_link` in each arm's
        # namespaced TF tree (`/left_arm/tf` and `/right_arm/tf`).
        self._base_frames = {"left": "base_link", "right": "base_link"}
        self._tf_buffers = {side: Buffer() for side in self.SIDES}
        self._tf_subscriptions = []
        static_qos = rclpy.qos.QoSProfile(
            depth=100,
            durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
        )
        for side in self.SIDES:
            self._tf_subscriptions.extend(
                [
                    self.create_subscription(
                        TFMessage,
                        f"/{side}_arm/tf",
                        lambda message, arm=side: self._on_tf_message(arm, message, False),
                        qos_profile_sensor_data,
                    ),
                    self.create_subscription(
                        TFMessage,
                        f"/{side}_arm/tf_static",
                        lambda message, arm=side: self._on_tf_message(arm, message, True),
                        static_qos,
                    ),
                ]
            )
        self._camera_jpeg = None
        self._camera_sequence = 0
        self._camera_received = 0.0
        self._camera_overlay_active = False
        self._camera_overlay_received = None
        self._camera_width = 0
        self._camera_height = 0
        self._last_camera_encode = 0.0
        self._poses = {side: None for side in self.SIDES}
        self._pose_received = {side: 0.0 for side in self.SIDES}
        self._joints = {side: None for side in self.SIDES}
        self._joint_received = {side: 0.0 for side in self.SIDES}
        self._rcms = {side: None for side in self.SIDES}
        self._rcm_received = {side: 0.0 for side in self.SIDES}
        self._busy = {side: False for side in self.SIDES}
        self._active_arm = None
        self._active_gripper = None
        self._agent_last_action = 0.0
        self._active_since = 0.0
        self._active_saw_busy = False
        self._teach_recording = False
        self._teach_started = 0.0
        self._teach_actions = []
        self._teach_start_poses = {}
        self._teach_start_joints = {}
        self._teach_lock = threading.Lock()
        # One synchronized video+trajectory take at a time. `state` drives the
        # page: idle -> recording -> finalizing (encoding) -> idle. The camera
        # callback reads `recorder` without a lock; FrameRecorder is internally
        # thread safe and a late submit only costs a dropped-frame count.
        self._session = {
            "state": "idle",
            "recorder": None,
            "take_id": None,
            "take_dir": None,
            "t0_monotonic": 0.0,
            "t0_utc": None,
            "created_utc": None,
            "elapsed_sec": 0.0,
            "frames": 0,
            "frames_dropped": 0,
            "frame_writer_error": None,
            "actions": 0,
            "last_take_path": None,
            "last_video_status": None,
            "last_message": None,
        }
        data_directory = self.get_parameter("data_directory").value
        if not data_directory:
            package_share = get_package_share_directory("rm_rcm_web_teleop")
            workspace_root = os.path.dirname(
                os.path.dirname(os.path.dirname(os.path.dirname(package_share)))
            )
            data_directory = os.path.join(workspace_root, "data")
        data_directory = os.path.abspath(os.path.expanduser(data_directory))
        self._data_directory = data_directory
        os.makedirs(self._data_directory, mode=0o700, exist_ok=True)
        self._sessions_directory = os.path.join(data_directory, "sessions")
        calibration_file = self.get_parameter("calibration_file").value
        self._calibration_path = os.path.abspath(os.path.expanduser(
            calibration_file or os.path.join(data_directory, "calibration", "dual_rcm_points.json")
        ))
        self._target_pubs = {}
        self._stop_pubs = {}
        config_path = os.path.join(
            get_package_share_directory("rm_rcm_web_teleop"), "config", "scs215.yaml"
        )
        with open(config_path, "r", encoding="utf-8") as stream:
            servo_config = yaml.safe_load(stream)
        self._grippers = {
            side: ServoController(servo_config["servos"][side])
            for side in self.SIDES
        }
        self._gripper_locks = {side: threading.Lock() for side in self.SIDES}
        self._camera_sub = self.create_subscription(
            Image,
            self._camera_topic,
            self._on_camera_image,
            qos_profile_sensor_data,
        )
        self._camera_overlay_sub = None
        if self._camera_overlay_enabled:
            self._camera_overlay_sub = self.create_subscription(
                Image,
                self._camera_overlay_topic,
                lambda message: self._on_camera_image(message, overlay=True),
                qos_profile_sensor_data,
            )
        self.get_logger().info(
            f"从 {self._calibration_path} 读取 RCM 标定；同步录制保存到 "
            f"{self._sessions_directory}"
        )

        for side in self.SIDES:
            gripper = self._grippers[side]
            if gripper.connected:
                self.get_logger().info(f"{side} SCS215 {gripper.message}")
            else:
                self.get_logger().error(f"{side} SCS215 未连接：{gripper.message}")
            topic_root = f"/{side}_arm/rcm_demo"
            self._target_pubs[side] = self.create_publisher(
                PoseStamped, f"{topic_root}/web_target", 10
            )
            self._stop_pubs[side] = self.create_publisher(
                Bool, f"{topic_root}/stop", 10
            )
            self.create_subscription(
                PoseStamped,
                f"{topic_root}/current_tool_pose",
                lambda msg, arm=side: self._on_pose(arm, msg),
                10,
            )
            self.create_subscription(
                JointState,
                f"/{side}_arm/joint_states",
                lambda msg, arm=side: self._on_joints(arm, msg),
                10,
            )
            self.create_subscription(
                PointStamped,
                f"{topic_root}/rcm_point",
                lambda msg, arm=side: self._on_rcm(arm, msg),
                10,
            )
            self.create_subscription(
                Bool,
                f"{topic_root}/motion_busy",
                lambda msg, arm=side: self._on_busy(arm, msg),
                rclpy.qos.QoSProfile(
                    depth=1,
                    durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
                    reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
                ),
            )
    def _on_pose(self, side, message):
        with self._lock:
            self._poses[side] = message
            self._pose_received[side] = time.monotonic()

    def _on_joints(self, side, message):
        with self._lock:
            self._joints[side] = message
            self._joint_received[side] = time.monotonic()

    def _on_rcm(self, side, message):
        with self._lock:
            self._rcms[side] = message
            self._rcm_received[side] = time.monotonic()
            with self._teach_lock:
                if self._session["state"] == "recording":
                    recorded = self._session.get("rcm_points", {}).get(side)
                    if recorded != self._rcm_to_document(message):
                        self._session["rcm_points_stable"] = False

    def _on_busy(self, side, message):
        with self._lock:
            self._busy[side] = message.data
            if side == self._active_arm:
                if message.data:
                    self._active_saw_busy = True
                elif self._active_saw_busy:
                    self._clear_active()

    def _on_camera_image(self, message, *, overlay=False):
        now = time.monotonic()
        if overlay:
            self._camera_overlay_received = now
        if (
            not overlay
            and self._camera_overlay_received is not None
            and now - self._camera_overlay_received < self.CAMERA_OVERLAY_TIMEOUT
        ):
            return
        if now - self._last_camera_encode < self.CAMERA_ENCODE_PERIOD:
            return
        self._last_camera_encode = now
        try:
            image = self._camera_bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
            success, encoded = cv2.imencode(
                ".jpg",
                image,
                [cv2.IMWRITE_JPEG_QUALITY, self._camera_jpeg_quality],
            )
            if not success:
                if overlay:
                    self._camera_overlay_received = None
                return
        except Exception as error:
            if overlay:
                self._camera_overlay_received = None
            self.get_logger().warning(f"Cannot encode camera frame: {error}")
            return

        jpeg = encoded.tobytes()
        with self._camera_condition:
            self._camera_jpeg = jpeg
            self._camera_sequence += 1
            self._camera_received = now
            self._camera_overlay_active = overlay
            self._camera_width = int(message.width)
            self._camera_height = int(message.height)
            self._camera_condition.notify_all()
            sequence = self._camera_sequence
            recorder = self._session["recorder"]
        # Enqueued outside the condition and without waiting: the operator steers
        # the robot through this same preview, so a slow disk may cost a recorded
        # frame but must never delay the picture. The 1/15 s throttle above also
        # keeps every gap above the recorder's 1/25 s PTS grid.
        if recorder is not None:
            recorder.submit(sequence, now, jpeg)

    def _on_tf_message(self, side, message, is_static):
        buffer = self._tf_buffers[side]
        for transform in message.transforms:
            try:
                if is_static:
                    buffer.set_transform_static(transform, f"{side}_arm")
                else:
                    buffer.set_transform(transform, f"{side}_arm")
            except TransformException as error:
                self.get_logger().debug(f"Ignoring invalid {side} TF: {error}")

    def wait_camera_frame(self, after_sequence, timeout):
        with self._camera_condition:
            if self._camera_sequence <= after_sequence:
                self._camera_condition.wait(timeout)
            if self._camera_sequence <= after_sequence:
                return after_sequence, None
            return self._camera_sequence, self._camera_jpeg

    def camera_state(self):
        with self._camera_condition:
            age = time.monotonic() - self._camera_received if self._camera_received else None
            return {
                "topic": self._camera_topic,
                "display_topic": (
                    self._camera_overlay_topic if self._camera_overlay_active else self._camera_topic
                ),
                "overlay_active": self._camera_overlay_active and age is not None
                and age < self.CAMERA_OVERLAY_TIMEOUT,
                "available": age is not None and age < 2.0,
                "age_sec": age,
                "width": self._camera_width,
                "height": self._camera_height,
                # Lets the page tell a live picture from a frozen one.
                "sequence": self._camera_sequence,
            }

    def agent_observation(self):
        """Return one bounded observation for an external vision agent."""
        with self._camera_condition:
            age = time.monotonic() - self._camera_received if self._camera_received else None
            jpeg = self._camera_jpeg
            sequence = self._camera_sequence
        observation = self.state()
        observation["agent"] = {
            "enabled": self._agent_enabled,
            "action_space": {
                "left": "[-1,1], one base-frame -X/+X translation step",
                "right": "[-1,1], one base-frame +X translation step",
                "forward": "[-1,1], one base-frame +Y translation step",
                "backward": "[-1,1], one base-frame -Y translation step",
                "up": "[-1,1], one base-frame +Z translation step",
                "down": "[-1,1], one base-frame -Z translation step",
                "insertion": "[-1,1], one axial insertion/retraction step",
                "roll": "[-1,1], one fine axial roll step",
                "tilt_x": "legacy [-1,1] RCM tilt input",
                "tilt_y": "legacy [-1,1] RCM tilt input",
                "gripper": ["hold", "open", "close"],
            },
            "max_action_hz": 1.0 / self._agent_max_action_period,
        }
        observation["image"] = {
            "available": jpeg is not None and age is not None and age < 2.0,
            "age_sec": age,
            "sequence": sequence,
            "mime_type": "image/jpeg",
            "base64": base64.b64encode(jpeg).decode("ascii") if jpeg else None,
        }
        return observation

    def agent_action(self, body):
        if not self._agent_enabled:
            return 403, {"accepted": False, "error": "agent control is disabled"}
        now = time.monotonic()
        if now - self._agent_last_action < self._agent_max_action_period:
            return 429, {"accepted": False, "error": "agent action rate limit exceeded"}
        if not isinstance(body, dict):
            return 400, {"accepted": False, "error": "JSON object required"}
        confidence = body.get("confidence", 1.0)
        try:
            confidence = float(confidence)
        except (TypeError, ValueError):
            return 400, {"accepted": False, "error": "confidence must be a number"}
        if not math.isfinite(confidence) or not 0.0 <= confidence <= 1.0:
            return 400, {"accepted": False, "error": "confidence must be in [0, 1]"}
        if confidence < 0.5:
            return 409, {"accepted": False, "error": "confidence is below 0.5"}
        arm = body.get("arm")
        if arm not in self.SIDES:
            return 400, {"accepted": False, "error": "arm must be left or right"}
        gripper = body.get("gripper", "hold")
        if gripper not in ("hold", "open", "close"):
            return 400, {"accepted": False, "error": "gripper must be hold, open, or close"}
        direction_keys = ("left", "right", "forward", "backward", "up", "down")
        values = {key: body.get(key, 0.0) for key in (*direction_keys, "insertion", "roll")}
        legacy_values = {key: body.get(key, 0.0) for key in ("tilt_x", "tilt_y")}
        try:
            values = {key: float(value) for key, value in values.items()}
            legacy_values = {key: float(value) for key, value in legacy_values.items()}
        except (TypeError, ValueError):
            return 400, {"accepted": False, "error": "action values must be numbers"}
        all_values = {**values, **legacy_values}
        if not all(math.isfinite(value) and -1.0 <= value <= 1.0 for value in all_values.values()):
            return 400, {"accepted": False, "error": "action values must be finite and in [-1, 1]"}
        has_direction = max(abs(values[key]) for key in direction_keys) >= 0.05
        has_legacy = max(abs(value) for value in legacy_values.values()) >= 0.05
        has_motion = max(abs(value) for value in values.values()) >= 0.05 or has_legacy
        if has_motion and gripper != "hold":
            return 409, {"accepted": False, "error": "send motion and gripper actions separately"}
        if not has_motion and gripper == "hold":
            return 400, {"accepted": False, "error": "action is empty"}

        status, result = 202, {"accepted": True, "arm": arm}
        if has_motion:
            if has_direction:
                jog_values = {
                    "arm": arm,
                    "control_mode": "cartesian",
                    "base_x": values["right"] - values["left"],
                    "base_y": values["forward"] - values["backward"],
                    "base_z": values["up"] - values["down"],
                    "insertion": values["insertion"],
                    "roll": values["roll"],
                }
            else:
                jog_values = {"arm": arm, **legacy_values, "insertion": values["insertion"], "roll": values["roll"]}
            status, result = self.jog(jog_values)
        if status < 300 and gripper != "hold":
            grip_status, grip_result = self.control_gripper(arm, gripper)
            if grip_status >= 300:
                return grip_status, {"accepted": False, "motion": result, "gripper": grip_result}
            result["gripper"] = grip_result
        if status < 300:
            self._agent_last_action = now
            result.update({"confidence": confidence, "accepted": True})
        return status, result

    def _clear_active(self):
        self._active_arm = None
        self._active_since = 0.0
        self._active_saw_busy = False

    def _load_calibration_points(self):
        try:
            with open(self._calibration_path, "r", encoding="utf-8") as stream:
                document = json.load(stream)
            if document.get("format") != "rm_dual_rcm_points_v2":
                return {}
            arms = document.get("arms", {})
            return {
                side: point
                for side in self.SIDES
                if isinstance((point := arms.get(side)), dict)
                and point.get("frame_id") == "world"
                and all(
                    isinstance(point.get(axis), (int, float))
                    and math.isfinite(point[axis])
                    for axis in ("x", "y", "z")
                )
            }
        except (OSError, ValueError, AttributeError):
            return {}

    def state(self):
        calibration_points = self._load_calibration_points()
        with self._lock:
            now = time.monotonic()
            if (
                self._active_arm is not None
                and not self._busy[self._active_arm]
                and not self._active_saw_busy
                and now - self._active_since > 3.0
            ):
                self._clear_active()

            arms = {}
            for side in self.SIDES:
                pose = self._poses[side]
                rcm = self._rcms[side]
                has_state = (
                    pose is not None
                    and rcm is not None
                    and now - self._pose_received[side] < 1.0
                    and now - self._rcm_received[side] < 1.0
                )
                rcm_valid = False
                rcm_initializing = False
                if has_state:
                    p = pose.pose.position
                    q = pose.pose.orientation
                    try:
                        axis = rotate_vector(
                            normalize_quaternion((q.x, q.y, q.z, q.w)), (0.0, 0.0, 1.0)
                        )
                        delta = (rcm.point.x - p.x, rcm.point.y - p.y, rcm.point.z - p.z)
                        offset = sum(delta[i] * axis[i] for i in range(3))
                        error = math.sqrt(sum((delta[i] - offset * axis[i]) ** 2 for i in range(3)))
                        radius = math.sqrt(sum(v * v for v in delta))
                        rcm_valid = error <= 0.002 and 0.02 <= radius <= 1.0
                        rcm_initializing = error <= 0.002 and radius < 0.02
                    except ValueError:
                        pass
                ready = has_state and (rcm_valid or rcm_initializing)
                busy = self._busy[side] or self._active_arm == side
                pose_available = (
                    pose is not None and now - self._pose_received[side] < 1.0
                )
                result = {
                    "ready": ready, "busy": busy,
                    "rcm_valid": rcm_valid, "pose_available": pose_available,
                    "rcm_initializing": rcm_initializing,
                    "gripper_ready": self._grippers[side].connected,
                    "gripper_message": self._grippers[side].message,
                }
                if ready:
                    p = pose.pose.position
                    q = pose.pose.orientation
                    result.update(
                        {
                            "frame": pose.header.frame_id,
                            "tip": {"x": p.x, "y": p.y, "z": p.z},
                            "orientation": {
                                "x": q.x,
                                "y": q.y,
                                "z": q.z,
                                "w": q.w,
                            },
                            "rcm": {
                                "x": rcm.point.x,
                                "y": rcm.point.y,
                                "z": rcm.point.z,
                            },
                            "tip_to_rcm_m": math.sqrt(
                                (p.x - rcm.point.x) ** 2
                                + (p.y - rcm.point.y) ** 2
                                + (p.z - rcm.point.z) ** 2
                            ),
                        }
                    )
                else:
                    mode_name = "仿真" if self._mode == "simulation" else "真机"
                    result["message"] = (
                        f"{side} 臂当前位姿不满足 RCM，请重新标定"
                        if has_state and not rcm_valid
                        else f"等待 {side} 臂 RCM {mode_name}状态"
                    )
                arms[side] = result
            with self._teach_lock:
                teaching = {
                    "recording": self._teach_recording,
                    "action_count": len(self._teach_actions),
                    "elapsed_sec": (
                        time.monotonic() - self._teach_started
                        if self._teach_recording else 0.0
                    ),
                }
            return {
                "mode": self._mode,
                "motion_mode": self._motion_mode,
                "control_mode": self._control_mode,
                "step_angle_deg": math.degrees(self._step_angle) * self._motion_multiplier(),
                "step_roll_deg": math.degrees(self._step_roll) * self._motion_multiplier(),
                "step_insertion_mm": self._step_insertion * 1000.0 * self._motion_multiplier(),
                "step_translation_mm": self._step_insertion * 1000.0 * self._motion_multiplier(),
                "locked_by": self._active_arm,
                "gripper_busy": self._active_gripper,
                "camera": self.camera_state(),
                "arms": arms,
                "teaching": teaching,
                "session": self.session_state(),
                "calibration_points": calibration_points,
                "calibration_file": self._calibration_path,
            }

    def _motion_multiplier(self):
        return self._large_step_multiplier if self._motion_mode == "large" else 1.0

    def set_motion_mode(self, mode):
        if mode in ("fine", "large"):
            control_mode = self._control_mode
        elif mode in ("rcm", "cartesian"):
            control_mode = mode
            mode = self._motion_mode
        else:
            return False, "invalid motion mode"
        with self._lock:
            if self._active_arm is not None or self._active_gripper is not None or any(self._busy.values()):
                return False, "请等待当前运动完成后再切换步长模式"
            self._motion_mode = mode
            self._control_mode = control_mode
        return True, "精细调整" if mode == "fine" else "大步长"

    def teaching_start(self):
        now = time.monotonic()
        with self._lock:
            with self._teach_lock:
                if self._session["state"] == "finalizing":
                    return False, "正在保存上一段录制，请稍候"
                if self._session["state"] != "idle":
                    return False, "already recording"
            if self._active_arm is not None or self._active_gripper is not None or any(self._busy.values()):
                return False, "请等待双臂和舵机动作完成后再开始记录"
            if any(
                self._poses[side] is None or now - self._pose_received[side] > 1.0
                for side in self.SIDES
            ):
                return False, "等待左右臂最新位姿后再开始记录"
            if any(
                self._joints[side] is None or now - self._joint_received[side] > 1.0
                for side in self.SIDES
            ):
                return False, "等待左右臂最新关节状态后再开始记录"
            camera_available = self.camera_state()["available"]
            if not camera_available:
                return False, "相机无图像，无法开始同步录制"
            if any(
                self._rcms[side] is None or now - self._rcm_received[side] > 1.0
                for side in self.SIDES
            ):
                return False, "等待左右臂最新 RCM 点后再开始记录"
            rcm_points = {
                side: self._rcm_to_document(self._rcms[side]) for side in self.SIDES
            }
            start_poses = {
                side: self._pose_to_document(self._poses[side])
                for side in self.SIDES
            }
            start_joints = {
                side: self._joint_to_document(self._joints[side])
                for side in self.SIDES
            }
            try:
                take_id, take_dir, created_utc = self._create_take_directory()
                recorder = FrameRecorder(os.path.join(take_dir, FRAME_DIR_NAME), now)
            except OSError as error:
                self.get_logger().error(f"无法开始同步录制：{error}")
                return False, f"无法创建录制目录：{error}"
            with self._teach_lock:
                self._teach_recording = True
                # The recorder and every action share this one origin, which is
                # what makes the alignment exact instead of measured.
                self._teach_started = now
                self._teach_actions = []
                self._teach_start_poses = start_poses
                self._teach_start_joints = start_joints
                self._session.update(
                    {
                        "state": "recording",
                        "recorder": recorder,
                        "take_id": take_id,
                        "take_dir": take_dir,
                        "t0_monotonic": now,
                        "t0_utc": datetime.now(timezone.utc).isoformat(),
                        "created_utc": created_utc,
                        "rcm_points": rcm_points,
                        "rcm_points_stable": True,
                        "elapsed_sec": 0.0,
                        "frames": 0,
                        "frames_dropped": 0,
                        "frame_writer_error": None,
                        "actions": 0,
                        "last_message": None,
                    }
                )
        message = "正在录制画面和轨迹"
        self.get_logger().info(f"{message}：{take_dir}")
        return True, message

    def _create_take_directory(self):
        """A fresh sessions/<take_id>/ that never overwrites an earlier take."""
        stamp = datetime.now(timezone.utc)
        base = f"take_{stamp.strftime('%Y%m%dT%H%M%S')}{stamp.microsecond // 1000:03d}Z"
        os.makedirs(self._sessions_directory, mode=0o700, exist_ok=True)
        for attempt in range(5):
            take_id = base if attempt == 0 else f"{base}_{attempt}"
            take_dir = os.path.join(self._sessions_directory, take_id)
            try:
                os.makedirs(take_dir, mode=0o700, exist_ok=False)
            except FileExistsError:
                continue  # a clock that repeats a millisecond must not cost a take
            return take_id, take_dir, stamp.isoformat()
        raise OSError(f"无法在 {self._sessions_directory} 创建新的录制目录")

    @staticmethod
    def _rcm_to_document(point):
        return {
            "frame_id": point.header.frame_id,
            "position": {"x": point.point.x, "y": point.point.y, "z": point.point.z},
        }

    @staticmethod
    def _pose_to_document(pose):
        p = pose.pose.position
        q = pose.pose.orientation
        return {
            "frame_id": pose.header.frame_id,
            "position": {"x": p.x, "y": p.y, "z": p.z},
            "orientation": {"x": q.x, "y": q.y, "z": q.z, "w": q.w},
        }

    @staticmethod
    def _joint_to_document(joints):
        return {
            "names": list(joints.name),
            "positions": [float(value) for value in joints.position],
        }

    def teaching_stop(self):
        with self._lock:
            with self._teach_lock:
                state = self._session["state"]
                if state == "finalizing":
                    return None, "正在保存上一段录制，请稍候"
                if state != "recording":
                    return None, "not recording"
                # Claim the take before releasing the lock: a second stop now sees
                # `finalizing` instead of starting a second finalize.
                self._session["state"] = "finalizing"
                self._teach_recording = False
                session = dict(self._session)
                actions = list(self._teach_actions)
                start_poses = dict(self._teach_start_poses)
                start_joints = dict(self._teach_start_joints)
        # The camera callback stops feeding the recorder here, so the frames that
        # arrived while the button was being pressed are still in the queue.
        self._session["recorder"] = None

        stop_monotonic = time.monotonic()
        try:
            result = self._finalize_take(
                session, stop_monotonic, actions, start_poses, start_joints
            )
        except Exception as error:  # a take must never wedge the state machine
            self.get_logger().error(f"录制收尾失败：{error}")
            result = {
                "take_dir": session["take_dir"],
                "video_status": None,
                "message": f"保存失败：{error}",
            }
        with self._teach_lock:
            self._session.update(
                {
                    "state": "idle",
                    "recorder": None,
                    "take_id": None,
                    "take_dir": None,
                    "t0_monotonic": 0.0,
                    "last_take_path": result["take_dir"],
                    "last_video_status": result["video_status"],
                    "last_message": result["message"],
                }
            )
        return result["take_dir"], result["message"]

    def _finalize_take(
        self, session, stop_monotonic, actions, start_poses, start_joints, interrupted=False
    ):
        """Write a finished take's files, then encode its video. Never raises."""
        recorder = session["recorder"]
        take_dir = session["take_dir"]
        if recorder is not None:
            recorder.stop()
        frames = list(recorder.frames) if recorder is not None else []
        write_error = recorder.write_error if recorder is not None else None
        dropped_full = recorder.dropped_full if recorder is not None else 0
        dropped_after_stop = recorder.dropped_after_stop if recorder is not None else 0

        if not frames and not actions:
            # Nothing at all was captured, so leave no empty take behind and keep
            # the reply the page has always understood.
            shutil.rmtree(take_dir, ignore_errors=True)
            return {"take_dir": None, "video_status": None, "message": "no accepted actions"}

        durations = frame_durations(frames, stop_monotonic)
        rows = frame_rows(frames, durations, session["t0_monotonic"])
        if frames:
            write_frames_csv(take_dir, rows)
            write_frames_txt(take_dir, [row["index"] for row in rows], durations)

        # The trajectory keeps the format rcm_teaching_playback already reads; only
        # where it is stored changed.
        trajectory = {"status": "no_actions", "file": None, "action_count": 0}
        if actions:
            trajectory = {
                "status": "ok",
                "file": TRAJECTORY_NAME,
                "action_count": len(actions),
            }
            write_trajectory_json(
                take_dir,
                {
                    "format": "rm_rcm_teaching_v2",
                    "created_utc": session["created_utc"],
                    "step_angle_deg": math.degrees(self._step_angle),
                    "step_roll_deg": math.degrees(self._step_roll),
                    "step_insertion_m": self._step_insertion,
                    "start_poses": start_poses,
                    "start_joints": start_joints,
                    "rcm_points": session.get("rcm_points"),
                    "rcm_points_stable": session.get("rcm_points_stable", False),
                    "actions": actions,
                    "duration_sec": actions[-1]["time_sec"] if actions else 0.0,
                },
            )

        if interrupted:
            video = {
                "status": "interrupted",
                "file": None,
                "frames_kept": bool(frames),
                "error": "节点在录制结束前退出，未编码；用 rcm_encode_session 补编码",
            }
        else:
            video = self._encode_take(take_dir, frames, rows, write_error)
            if not frames and actions:
                video["status"] = "trajectory_only"

        manifest = build_manifest(
            take_id=session["take_id"],
            created_utc=session["created_utc"],
            closed_utc=datetime.now(timezone.utc).isoformat(),
            t0_monotonic=session["t0_monotonic"],
            t0_utc=session["t0_utc"],
            frames=frames,
            stop_monotonic=stop_monotonic,
            dropped_full=dropped_full,
            dropped_after_stop=dropped_after_stop,
            write_error=write_error,
            camera={
                "topic": self._camera_topic,
                "width": self._camera_width,
                "height": self._camera_height,
                "jpeg_quality": self._camera_jpeg_quality,
                "encode_fps_limit": round(1.0 / self.CAMERA_ENCODE_PERIOD, 3),
            },
            video=video,
            trajectory=trajectory,
        )
        write_manifest(take_dir, manifest)

        message = f"已保存 {len(frames)} 帧 / {len(actions)} 个动作 → {take_dir}"
        if video["status"] == "trajectory_only":
            message = f"已保存轨迹（{len(actions)} 个动作） → {take_dir}"
        elif video["status"] != STATUS_OK:
            message += f"；视频未生成（{video['status']}），原始帧已保留"
            self.get_logger().error(message)
        else:
            self.get_logger().info(
                f"{message}（PTS 与采集时刻最大偏差 "
                f"{video.get('pts_max_error_sec')} 秒）"
            )
        return {
            "take_dir": take_dir,
            "video_status": video["status"],
            "message": message,
        }

    def _encode_take(self, take_dir, frames, rows, write_error):
        """Encode video.mp4, then fold the real frame timestamps into frames.csv."""
        if not frames:
            return {"status": "no_frames", "file": None, "frames_kept": False}
        if len(frames) < MIN_FRAMES_FOR_VIDEO:
            return {
                "status": "too_few_frames",
                "file": None,
                "frames_kept": True,
                "error": f"only {len(frames)} frame(s); no video to encode",
            }
        if write_error is not None:
            # Frames are missing from the middle of the take, so encoding the rest
            # would silently shorten the video and slide every later frame out of
            # alignment. Keep the frames and let a human decide.
            return {
                "status": "write_error",
                "file": None,
                "frames_kept": True,
                "error": write_error,
            }
        ffmpeg = find_ffmpeg()
        if ffmpeg is None:
            return {
                "status": "ffmpeg_missing",
                "file": None,
                "frames_kept": True,
                "error": "ffmpeg 不在 PATH 上；用 rcm_encode_session 补编码",
            }
        result = encode_video(take_dir, ffmpeg)
        video = {
            "status": result["status"],
            "file": VIDEO_NAME if result["status"] == STATUS_OK else None,
            "frames_kept": result["status"] != STATUS_OK,
            "ffmpeg": result.get("ffmpeg_version"),
            "frame_count": result.get("frame_count"),
            "command": result.get("command"),
            "encode_log": (
                ENCODE_LOG_NAME if result["status"] != STATUS_OK else None
            ),
            "stderr": result.get("stderr"),
        }
        if result["status"] != STATUS_OK:
            return video
        video["pts_max_error_sec"] = record_encoded_pts(take_dir, rows, result)
        shutil.rmtree(os.path.join(take_dir, FRAME_DIR_NAME), ignore_errors=True)
        for name in (CONCAT_NAME, ENCODE_LOG_NAME):
            try:
                os.unlink(os.path.join(take_dir, name))
            except OSError:
                pass
        video["frames_removed_after_encode"] = True
        return video

    def session_state(self):
        """Recording status for the page, cheap enough to poll once a second."""
        session = self._session
        if session["state"] == "recording":
            recorder = session["recorder"]
            if recorder is not None:
                session["frames"] = recorder.count
                session["frames_dropped"] = recorder.dropped_full
                session["frame_writer_error"] = recorder.write_error
                session["elapsed_sec"] = time.monotonic() - session["t0_monotonic"]
        with self._teach_lock:
            session["actions"] = len(self._teach_actions)
        return {
            key: session[key]
            for key in (
                "state",
                "take_id",
                "take_dir",
                "elapsed_sec",
                "frames",
                "frames_dropped",
                "frame_writer_error",
                "actions",
                "last_take_path",
                "last_video_status",
                "last_message",
            )
        }

    def _abort_session(self):
        """Close a take left open by shutdown: keep everything, skip the encode."""
        with self._teach_lock:
            if self._session["state"] != "recording":
                return
            self._session["state"] = "finalizing"
            self._teach_recording = False
            # Snapshot before detaching the recorder: the finalize below needs it
            # to collect the frames, and losing it here would throw them away.
            session = dict(self._session)
            self._session["recorder"] = None
            actions = list(self._teach_actions)
            start_poses = dict(self._teach_start_poses)
            start_joints = dict(self._teach_start_joints)
        try:
            self._finalize_take(
                session,
                time.monotonic(),
                actions,
                start_poses,
                start_joints,
                interrupted=True,
            )
        except Exception as error:
            self.get_logger().error(f"退出时录制收尾失败：{error}")

    def teaching_record_action(self, side, target):
        with self._teach_lock:
            if not self._teach_recording:
                return
            message = target.pose
            self._teach_actions.append(
                {
                    "time_sec": round(time.monotonic() - self._teach_started, 4),
                    "arm": side,
                    "frame_id": target.header.frame_id,
                    "position": {
                        "x": message.position.x,
                        "y": message.position.y,
                        "z": message.position.z,
                    },
                    "orientation": {
                        "x": message.orientation.x,
                        "y": message.orientation.y,
                        "z": message.orientation.z,
                        "w": message.orientation.w,
                    },
                }
            )

    def teaching_record_gripper(self, side, action):
        with self._teach_lock:
            if not self._teach_recording:
                return
            self._teach_actions.append(
                {
                    "time_sec": round(time.monotonic() - self._teach_started, 4),
                    "type": "gripper",
                    "arm": side,
                    "action": action,
                }
            )

    def jog(self, body):
        side = body.get("arm")
        if side not in self.SIDES:
            return 400, {"error": "arm must be left or right"}
        try:
            tilt_x = float(body.get("tilt_x", 0.0))
            tilt_y = float(body.get("tilt_y", 0.0))
            insertion = float(body.get("insertion", 0.0))
            roll = float(body.get("roll", 0.0))
            base_x = float(body.get("base_x", tilt_x))
            base_y = float(body.get("base_y", tilt_y))
            base_z = float(body.get("base_z", 0.0))
        except (TypeError, ValueError):
            return 400, {"error": "joystick values must be numbers"}
        if not all(math.isfinite(v) for v in (tilt_x, tilt_y, insertion, roll, base_x, base_y, base_z)):
            return 400, {"error": "joystick values must be finite"}
        tilt_x = clamp(tilt_x, -1.0, 1.0)
        tilt_y = clamp(tilt_y, -1.0, 1.0)
        insertion = clamp(insertion, -1.0, 1.0)
        roll = clamp(roll, -1.0, 1.0)
        base_x = clamp(base_x, -1.0, 1.0)
        base_y = clamp(base_y, -1.0, 1.0)
        base_z = clamp(base_z, -1.0, 1.0)
        if max(abs(tilt_x), abs(tilt_y), abs(insertion), abs(roll), abs(base_x), abs(base_y), abs(base_z)) < 0.05:
            return 400, {"error": "no joystick input"}

        with self._lock:
            now = time.monotonic()
            if self._active_arm is not None or self._active_gripper is not None or any(self._busy.values()):
                return 409, {"error": "another arm is moving; wait for it to stop"}
            pose = self._poses[side]
            rcm = self._rcms[side]
            if (
                pose is None
                or rcm is None
                or now - self._pose_received[side] >= 1.0
                or now - self._rcm_received[side] >= 1.0
            ):
                return 503, {"error": f"{side} arm RCM state is unavailable"}

            p = pose.pose.position
            q_msg = pose.pose.orientation
            q_current = normalize_quaternion((q_msg.x, q_msg.y, q_msg.z, q_msg.w))
            current_axis = rotate_vector(q_current, (0.0, 0.0, 1.0))
            delta_to_rcm = (rcm.point.x - p.x, rcm.point.y - p.y, rcm.point.z - p.z)
            axial = sum(delta_to_rcm[i] * current_axis[i] for i in range(3))
            rcm_error = math.sqrt(sum((delta_to_rcm[i] - axial * current_axis[i]) ** 2 for i in range(3)))
            current_radius = math.sqrt(sum(value * value for value in delta_to_rcm))
            if rcm_error > 0.002:
                return 409, {"error": f"当前姿态偏离 RCM 轴线 {rcm_error * 1000:.1f} mm，请先重新标定"}
            initializing = current_radius < 0.02
            multiplier = self._motion_multiplier()
            control_mode = body.get("control_mode", self._control_mode)
            if control_mode not in ("rcm", "cartesian"):
                return 400, {"error": "invalid control mode"}
            if control_mode == "cartesian":
                # In Cartesian mode the pad controls base-frame X/Y and the two
                # insertion buttons control base-frame Z. The resulting point is
                # projected back onto the RCM ray by reorienting the tool axis.
                base_delta = (base_x, base_y, base_z)
                try:
                    transform = self._tf_buffers[side].lookup_transform(
                        pose.header.frame_id, self._base_frames[side], rclpy.time.Time()
                    )
                except TransformException as error:
                    return 503, {"error": f"无法获取 {self._base_frames[side]} 到 {pose.header.frame_id} 的坐标变换"}
                tf_q = transform.transform.rotation
                delta = rotate_vector((tf_q.x, tf_q.y, tf_q.z, tf_q.w), base_delta)
                target_position = tuple(
                    (p.x, p.y, p.z)[i]
                    + delta[i] * self._step_insertion * multiplier
                    + current_axis[i] * insertion * self._step_insertion * multiplier
                    for i in range(3)
                )
                target_from_rcm = tuple(
                    target_position[i] - (rcm.point.x, rcm.point.y, rcm.point.z)[i]
                    for i in range(3)
                )
                radius = math.sqrt(sum(value * value for value in target_from_rcm))
                if not 1e-4 < radius <= 1.0:
                    return 400, {"error": "requested tip position is outside the supported range"}
                target_axis = tuple(value / radius for value in target_from_rcm)
                dot = clamp(sum(current_axis[i] * target_axis[i] for i in range(3)), -1.0, 1.0)
                cross = (
                    current_axis[1] * target_axis[2] - current_axis[2] * target_axis[1],
                    current_axis[2] * target_axis[0] - current_axis[0] * target_axis[2],
                    current_axis[0] * target_axis[1] - current_axis[1] * target_axis[0],
                )
                if dot < -0.999999:
                    q_delta = (1.0, 0.0, 0.0, 0.0)
                else:
                    q_delta = normalize_quaternion((cross[0], cross[1], cross[2], 1.0 + dot))
                q_target = multiply_quaternions(q_delta, q_current)
            else:
                if initializing and (abs(tilt_x) >= 0.05 or abs(tilt_y) >= 0.05 or abs(roll) >= 0.05):
                    return 409, {"error": "尖端距 RCM 不足 20 mm，初始化阶段只允许沿器具轴线进退"}
                if initializing:
                    q_delta = (0.0, 0.0, 0.0, 1.0)
                    target_axis = current_axis
                else:
                    qx = (
                        math.sin(-tilt_y * self._step_angle * multiplier / 2.0),
                        0.0,
                        0.0,
                        math.cos(tilt_y * self._step_angle * multiplier / 2.0),
                    )
                    qy = (
                        0.0,
                        math.sin(tilt_x * self._step_angle * multiplier / 2.0),
                        0.0,
                        math.cos(tilt_x * self._step_angle * multiplier / 2.0),
                    )
                    q_delta = multiply_quaternions(qx, qy)
                    target_axis = rotate_vector(q_delta, current_axis)
                radius = current_radius + insertion * self._step_insertion * multiplier
                min_radius = 1e-4 if initializing else 0.02
                if not initializing and insertion < 0.0 and radius < min_radius:
                    radius = min_radius
                if not min_radius <= radius <= 1.0:
                    return 400, {"error": "requested insertion is outside the supported range"}
                q_target = multiply_quaternions(q_delta, q_current)

            target = PoseStamped()
            target.header = pose.header
            target.header.stamp = self.get_clock().now().to_msg()
            target.pose.position.x = rcm.point.x + radius * target_axis[0]
            target.pose.position.y = rcm.point.y + radius * target_axis[1]
            target.pose.position.z = rcm.point.z + radius * target_axis[2]
            q_roll = (
                0.0,
                0.0,
                    math.sin(roll * self._step_roll * multiplier / 2.0),
                math.cos(roll * self._step_roll * multiplier / 2.0),
            )
            q_target = normalize_quaternion(multiply_quaternions(q_target, q_roll))
            target.pose.orientation.x = q_target[0]
            target.pose.orientation.y = q_target[1]
            target.pose.orientation.z = q_target[2]
            target.pose.orientation.w = q_target[3]
            self._active_arm = side
            self._active_since = now
            self._active_saw_busy = False

        self._target_pubs[side].publish(target)
        self.teaching_record_action(side, target)
        return 202, {"accepted": True, "arm": side}

    def stop(self, side):
        if side not in self.SIDES:
            return False
        with self._lock:
            if self._active_arm not in (None, side):
                return False
        message = Bool()
        message.data = True
        self._stop_pubs[side].publish(message)
        return True

    def control_gripper(self, side, action):
        if side not in self.SIDES or action not in ("open", "close"):
            return 400, {"error": "arm/action must be left or right and open or close"}
        lock = self._gripper_locks[side]
        if not lock.acquire(blocking=False):
            return 409, {"error": "该侧舵机命令正在执行"}
        with self._lock:
            if self._active_arm is not None or self._active_gripper is not None or any(self._busy.values()):
                lock.release()
                return 409, {"error": "请等待当前机械臂或舵机动作结束"}
            self._active_gripper = side
        try:
            success, message = self._grippers[side].set_grip(action)
            if not success:
                return 503, {"error": message}
            self.teaching_record_gripper(side, action)
            return 200, {"success": True, "message": message}
        finally:
            lock.release()
            with self._lock:
                self._active_gripper = None

    def destroy_node(self):
        # A take interrupted by Ctrl-C keeps its frames, trajectory and manifest so
        # it can be finished later; only the encode is skipped.
        self._abort_session()
        for gripper in self._grippers.values():
            gripper.close()
        return super().destroy_node()

def make_handler(node, page):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, _format, *_args):
            return

        def _send(self, status, payload, content_type="application/json; charset=utf-8"):
            data = payload if isinstance(payload, bytes) else json.dumps(payload).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def _body(self):
            length = int(self.headers.get("Content-Length", "0"))
            if length > 4096:
                raise ValueError("request too large")
            try:
                body = json.loads(self.rfile.read(length).decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError) as error:
                raise ValueError("invalid JSON") from error
            if not isinstance(body, dict):
                raise ValueError("JSON object required")
            return body

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self._send(200, page, "text/html; charset=utf-8")
            elif self.path == "/api/state":
                self._send(200, node.state())
            elif self.path == "/api/agent/observe":
                self._send(200, node.agent_observation())
            elif self.path == "/camera.mjpg":
                self._stream_camera()
            else:
                self._send(404, {"error": "not found"})

        def _stream_camera(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
            self.send_header("Pragma", "no-cache")
            self.send_header("X-Accel-Buffering", "no")
            self.end_headers()
            sequence = 0
            try:
                while True:
                    sequence, jpeg = node.wait_camera_frame(sequence, 2.0)
                    if jpeg is None:
                        continue
                    self.wfile.write(
                        b"--frame\r\n"
                        b"Content-Type: image/jpeg\r\n"
                        + f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii")
                        + jpeg
                        + b"\r\n"
                    )
            except (BrokenPipeError, ConnectionResetError, TimeoutError):
                return

        def do_POST(self):
            if self.path not in (
                "/api/jog", "/api/stop", "/api/teaching/start", "/api/teaching/stop",
                "/api/motion-mode",
                "/api/gripper/open", "/api/gripper/close",
                "/api/agent/action",
            ):
                self._send(404, {"error": "not found"})
                return
            if self.path == "/api/teaching/start":
                accepted, message = node.teaching_start()
                self._send(202 if accepted else 409, {"accepted": accepted, "message": message})
                return
            if self.path == "/api/teaching/stop":
                path, message = node.teaching_stop()
                if path is None:
                    self._send(409, {"error": message})
                else:
                    self._send(200, {"saved": True, "path": path, "message": message})
                return
            try:
                body = self._body()
            except ValueError as error:
                code = 413 if str(error) == "request too large" else 400
                self._send(code, {"error": str(error)})
                return
            if self.path == "/api/agent/action":
                status, result = node.agent_action(body)
                self._send(status, result)
                return
            if self.path == "/api/motion-mode":
                accepted, message = node.set_motion_mode(body.get("mode"))
                self._send(200 if accepted else 409, {
                    "accepted": accepted,
                    "mode": body.get("mode"),
                    "message": message,
                })
                return
            if self.path == "/api/stop":
                if not node.stop(body.get("arm")):
                    self._send(409, {"error": "another arm is moving"})
                    return
                self._send(202, {"accepted": True})
                return
            if self.path.startswith("/api/gripper/"):
                status, result = node.control_gripper(
                    body.get("arm"), self.path.rsplit("/", 1)[-1]
                )
                self._send(status, result)
                return
            status, result = node.jog(body)
            self._send(status, result)

    return Handler


def main(args=None):
    rclpy.init(args=args)
    node = DualRcmWebTeleop()
    try:
        package_share = get_package_share_directory("rm_rcm_web_teleop")
        with open(os.path.join(package_share, "web", "dual.html"), "rb") as page_file:
            page = page_file.read()
        server = ThreadingHTTPServer((node._host, node._port), make_handler(node, page))
        server.daemon_threads = True
    except (OSError, ValueError) as error:
        node.get_logger().fatal(f"Cannot start dual RCM web teleop: {error}")
        node.destroy_node()
        rclpy.shutdown()
        return

    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f"Dual RCM web teleop ready at http://{node._host}:{node._port}")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
