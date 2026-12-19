#!/usr/bin/env python3
"""Web dashboard for the lesion task: watch, start, stop.

This process is a monitor plus two buttons. It does not own the motion and it
does **not** own the gripper serial ports -- ``lesion_autocut`` is the single
owner of both, and this page only renders what that process and the RCM nodes
report. See the note on ``/lesion/status`` below for why the gripper panel is
fed by the executor rather than probed here.

Emergency stop is a hardware-level stop: it latches locally, then publishes the
RCM stop, the driver stop and the driver emergency stop for both arms. It is
still not a substitute for the physical button -- software stop does not cut
servo enable.
"""

from __future__ import annotations

import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rm_ros_interfaces.msg import PerceptionScene, Stop
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger

from . import geometry, plan, status

# Latched by rm65_rcm_demo.cpp:75-76. Subscribing with a plain depth-10 profile
# misses the initial latch and the panel shows "unknown" until the arm first
# moves, which is exactly when an operator stops trusting it.
LATCHED_QOS = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
)

_UNSET = "unset"


class LesionDashboard(Node):
    SIDES = ("left", "right")

    def __init__(self):
        super().__init__("lesion_dashboard")
        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("port", 8780)
        self.declare_parameter("camera_topic", "/perception/overlay")
        self.declare_parameter("scene_topic", "/perception/scene")
        self.declare_parameter("status_topic", "/lesion/status")
        self.declare_parameter("start_service", "/lesion/start")
        self.declare_parameter("cancel_topic", "/lesion/cancel")
        self.declare_parameter("target_file", "")
        self.declare_parameter("config_file", "")
        self.declare_parameter("servo_config_file", "")
        self._host = str(self.get_parameter("host").value)
        self._port = int(self.get_parameter("port").value)
        self._camera_topic = str(self.get_parameter("camera_topic").value)
        self._scene_topic = str(self.get_parameter("scene_topic").value)
        self._status_topic = str(self.get_parameter("status_topic").value)
        self._start_service = str(self.get_parameter("start_service").value)
        self._cancel_topic = str(self.get_parameter("cancel_topic").value)
        if not 1 <= self._port <= 65535:
            raise ValueError("port must be between 1 and 65535")

        self._target_path = str(self.get_parameter("target_file").value) or (
            plan.default_target_path()
        )
        config_path = str(self.get_parameter("config_file").value) or (
            plan.default_config_path()
        )
        try:
            self._config = plan.load_task_config(config_path)
        except Exception as error:  # pragma: no cover - only on a broken install
            self.get_logger().warning(f"读取任务配置 {config_path} 失败：{error}")
            self._config = plan.TaskConfig()

        self._lock = threading.RLock()
        self._camera_condition = threading.Condition()
        self._camera_bridge = CvBridge()
        self._camera_jpeg = None
        self._camera_sequence = 0
        self._camera_received = 0.0
        self._camera_width = 0
        self._camera_height = 0
        self._last_camera_encode = 0.0
        self._scene = None
        self._scene_received = 0.0
        self._task_status = None
        self._task_status_received = 0.0
        self._task_error = ""
        self._estop_latched = False
        self._estop_time = 0.0
        self._target = None
        self._target_error = "尚未读取标定文件"
        self._target_mtime = _UNSET
        self._servo_ports = self._load_servo_ports()
        self._arms = {
            side: {
                "pose": None,
                "pose_at": 0.0,
                "rcm": None,
                "rcm_at": 0.0,
                "busy": False,
                "busy_at": 0.0,
                "estop_ack": None,
            }
            for side in self.SIDES
        }

        self._cancel_pub = self.create_publisher(Bool, self._cancel_topic, 10)
        self._rcm_stop_pubs = {}
        self._driver_stop_pubs = {}
        self._driver_estop_pubs = {}
        self._start_client = self.create_client(Trigger, self._start_service)

        self.create_timer(1.0, self._refresh_calibration)
        self.create_subscription(PerceptionScene, self._scene_topic, self._on_scene, 10)
        self.create_subscription(
            String, self._status_topic, self._on_task_status, 10
        )
        self.create_subscription(
            Image, self._camera_topic, self._on_camera_image, qos_profile_sensor_data
        )
        for side in self.SIDES:
            root = f"/{side}_arm"
            self._rcm_stop_pubs[side] = self.create_publisher(
                Bool, f"{root}/rcm_demo/stop", 10
            )
            self._driver_stop_pubs[side] = self.create_publisher(
                Empty, f"{root}/rm_driver/move_stop_cmd", 10
            )
            self._driver_estop_pubs[side] = self.create_publisher(
                Stop, f"{root}/rm_driver/emergency_stop_cmd", 10
            )
            self.create_subscription(
                PoseStamped,
                f"{root}/rcm_demo/current_tool_pose",
                lambda message, arm=side: self._on_pose(arm, message),
                10,
            )
            self.create_subscription(
                PointStamped,
                f"{root}/rcm_demo/rcm_point",
                lambda message, arm=side: self._on_rcm(arm, message),
                10,
            )
            self.create_subscription(
                Bool,
                f"{root}/rcm_demo/motion_busy",
                lambda message, arm=side: self._on_busy(arm, message),
                LATCHED_QOS,
            )
            self.create_subscription(
                Bool,
                f"{root}/rm_driver/emergency_stop_result",
                lambda message, arm=side: self._on_estop_ack(arm, message),
                10,
            )

        self.get_logger().info(
            f"病灶任务监控已就绪；相机 {self._camera_topic}，"
            f"HTTP http://{self._host}:{self._port}"
        )

    # ------------------------------------------------------------- read-only

    def _load_servo_ports(self):
        """Read the SCS215 port names without touching the ports themselves.

        Only the YAML is opened. Opening the device would make this process a
        second reader on a tty that ``lesion_autocut`` owns, and the SCS215
        protocol cannot tell two processes' replies apart.
        """
        filename = str(self.get_parameter("servo_config_file").value)
        if not filename:
            try:
                filename = os.path.join(
                    get_package_share_directory("rm_rcm_web_teleop"),
                    "config",
                    "scs215.yaml",
                )
            except Exception:  # pragma: no cover - only on a partial install
                return {}
        try:
            with open(os.path.expanduser(filename), "r", encoding="utf-8") as stream:
                servos = (yaml.safe_load(stream) or {}).get("servos", {})
        except (OSError, ValueError, TypeError, AttributeError) as error:
            self.get_logger().warning(f"读取舵机配置 {filename} 失败：{error}")
            return {}
        return {
            side: str(settings.get("port", ""))
            for side, settings in servos.items()
            if isinstance(settings, dict)
        }

    # --------------------------------------------------------------- updates

    def _refresh_calibration(self):
        """Cache the calibration and task config, reloading when the file changes.

        Polled rather than read per request: the page asks for state twice a
        second and the file only changes when someone re-runs lesion_calibrate.
        """
        path = self._target_path
        try:
            mtime = os.path.getmtime(path)
        except OSError:
            mtime = None
        with self._lock:
            if mtime == self._target_mtime:
                return
        if mtime is None:
            target, error = None, f"未找到病灶标定文件 {path}，请先运行 lesion_calibrate"
        else:
            try:
                target, error = plan.load_lesion_target(path), ""
            except Exception as exc:
                target, error = None, f"标定文件无法读取：{exc}"
        with self._lock:
            self._target, self._target_error, self._target_mtime = target, error, mtime

    def _on_scene(self, message):
        with self._lock:
            self._scene = message
            self._scene_received = time.monotonic()

    def _on_task_status(self, message):
        try:
            payload = json.loads(message.data)
            if not isinstance(payload, dict):
                raise ValueError("payload is not an object")
        except (ValueError, TypeError) as error:
            with self._lock:
                self._task_error = f"任务状态无法解析：{error}"
            return
        with self._lock:
            self._task_status = payload
            self._task_status_received = time.monotonic()
            self._task_error = ""

    def _on_pose(self, side, message):
        with self._lock:
            self._arms[side]["pose"] = message
            self._arms[side]["pose_at"] = time.monotonic()

    def _on_rcm(self, side, message):
        with self._lock:
            self._arms[side]["rcm"] = message
            self._arms[side]["rcm_at"] = time.monotonic()

    def _on_busy(self, side, message):
        with self._lock:
            self._arms[side]["busy"] = bool(message.data)
            self._arms[side]["busy_at"] = time.monotonic()

    def _on_estop_ack(self, side, message):
        with self._lock:
            self._arms[side]["estop_ack"] = bool(message.data)

    # --------------------------------------------------------------- camera

    def _on_camera_image(self, message):
        now = time.monotonic()
        if now - self._last_camera_encode < 1.0 / 12.0:
            return
        self._last_camera_encode = now
        try:
            image = self._camera_bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
            ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 78])
            if not ok:
                return
        except Exception as error:
            self.get_logger().warning(f"相机图像编码失败：{error}")
            return
        with self._camera_condition:
            self._camera_jpeg = encoded.tobytes()
            self._camera_sequence += 1
            self._camera_received = now
            self._camera_width = int(message.width)
            self._camera_height = int(message.height)
            self._camera_condition.notify_all()

    def wait_camera_frame(self, after_sequence, timeout):
        with self._camera_condition:
            if self._camera_sequence <= after_sequence:
                self._camera_condition.wait(timeout)
            if self._camera_sequence <= after_sequence:
                return after_sequence, None
            return self._camera_sequence, self._camera_jpeg

    def _camera_state(self):
        with self._camera_condition:
            age = (
                time.monotonic() - self._camera_received
                if self._camera_received
                else None
            )
            return {
                "online": age is not None and age < 2.0,
                "topic": self._camera_topic,
                "age_sec": age,
                "width": self._camera_width,
                "height": self._camera_height,
            }

    # ----------------------------------------------------------- arm grading

    def _arm_state(self, side, sample, target, now):
        pose_online = sample["pose"] is not None and now - sample["pose_at"] < 1.0
        rcm_online = sample["rcm"] is not None and now - sample["rcm_at"] < 1.0
        online = pose_online and rcm_online
        frame = ""
        frame_match = False
        geometry_error = ""
        tip_radius_m = None
        axis_error_m = None
        if online:
            pose, rcm = sample["pose"], sample["rcm"]
            frame = pose.header.frame_id
            frame_match = frame == rcm.header.frame_id
            try:
                quaternion = geometry.normalize_quaternion(
                    (
                        pose.pose.orientation.x,
                        pose.pose.orientation.y,
                        pose.pose.orientation.z,
                        pose.pose.orientation.w,
                    )
                )
                axis = geometry.tool_axis_from_quaternion(quaternion)
                position = pose.pose.position
                tip = (position.x, position.y, position.z)
                pivot = (rcm.point.x, rcm.point.y, rcm.point.z)
                geometry.require_finite(tip, "current tip")
                geometry.require_finite(pivot, "RCM point")
                to_tip = geometry.subtract(tip, pivot)
                tip_radius_m = geometry.norm(to_tip)
                axial = geometry.dot(to_tip, axis)
                axis_error_m = geometry.norm(
                    geometry.subtract(to_tip, geometry.scale(axis, axial))
                )
            except (ValueError, OverflowError) as error:
                geometry_error = str(error)

        drift_m = None
        recorded = (target.rcm_at_calibration or {}).get(side) if target else None
        if recorded is not None and online:
            drift_m = geometry.distance(
                (sample["rcm"].point.x, sample["rcm"].point.y, sample["rcm"].point.z),
                recorded,
            )

        level, text = status.rcm_health(
            pose_online=online,
            frame_match=frame_match,
            geometry_error=geometry_error,
            tip_radius_m=tip_radius_m,
            axis_error_m=axis_error_m,
            drift_m=drift_m,
            tolerance_m=self._config.rcm_consistency_tolerance_m,
            frame=frame,
        )
        return {
            "online": online,
            "pose_online": pose_online,
            "rcm_online": rcm_online,
            "rcm_level": level,
            "rcm_text": text,
            "rcm_valid": level == status.LEVEL_OK,
            "frame": frame,
            "tip_radius_m": tip_radius_m,
            "axis_error_mm": axis_error_m * 1000.0 if axis_error_m is not None else None,
            "drift_mm": drift_m * 1000.0 if drift_m is not None else None,
            "busy": sample["busy"],
            "estop_ack": sample["estop_ack"],
        }

    # ----------------------------------------------------------------- state

    def _scene_state(self, scene, age):
        ready = bool(scene is not None and age is not None and age < 1.0)
        # Display only: the lesion task plans from the calibration, not from the
        # segmentation, so a scene that is merely incomplete is still shown.
        valid = bool(ready and scene.valid)
        return {
            "online": ready,
            "valid": valid,
            "transform_valid": bool(scene.transform_valid) if ready else False,
            "obstacles_valid": bool(scene.obstacles_valid) if ready else False,
            "frame": scene.header.frame_id if ready else "",
            "age_sec": age,
            "status": scene.status if ready else "等待感知场景",
            "obstacles_status": scene.obstacles_status if ready else "等待障碍物几何",
        }

    def state(self):
        now = time.monotonic()
        with self._lock:
            task = self._task_status
            task_age = now - self._task_status_received if task else None
            scene = self._scene
            scene_age = now - self._scene_received if scene else None
            samples = {side: dict(self._arms[side]) for side in self.SIDES}
            target = self._target
            target_error = self._target_error
            estop_latched = self._estop_latched
            estop_time = self._estop_time

        camera = self._camera_state()
        scene_state = self._scene_state(scene, scene_age)
        arms = {
            side: self._arm_state(side, samples[side], target, now) for side in self.SIDES
        }
        for side in self.SIDES:
            gripper = (task or {}).get("grippers", {}).get(side) or {}
            port = gripper.get("port") or self._servo_ports.get(side, "")
            arms[side]["gripper"] = {
                "connected": bool(gripper.get("connected")),
                "port": port,
                "message": gripper.get("message", "等待任务程序上报"),
            }

        task_online = task_age is not None and task_age < 2.0
        mission = {
            "online": task_online,
            "state": (task or {}).get("state", status.IDLE) if task_online else "UNKNOWN",
            "step": (task or {}).get("step", "") if task_online else "",
            "step_index": int((task or {}).get("step_index", 0)) if task_online else 0,
            "total_steps": int((task or {}).get("total_steps", 0)) if task_online else 0,
            "progress": float((task or {}).get("progress", 0.0)) if task_online else 0.0,
            "blockers": list((task or {}).get("blockers", [])) if task_online else [],
            "message": (task or {}).get("message", "") if task_online else (
                self._task_error or "任务程序未运行"
            ),
            "target_loaded": bool((task or {}).get("target_loaded")) if task_online else False,
            "age_sec": task_age,
        }
        start_channel = bool(self._start_client.service_is_ready())
        arms_ready = all(
            arms[side]["online"] and arms[side]["rcm_valid"] for side in self.SIDES
        )

        blockers = []
        if estop_latched:
            blockers.append("急停已锁定，请检查机械臂并重启 dashboard")
        if not task_online:
            blockers.append(
                "任务程序未运行；请用 ros2 launch mis_lesion_task lesion_task.launch.py 启动"
            )
        else:
            blockers.extend(mission["blockers"])
            if mission["state"] == status.EXECUTING:
                blockers.append("任务正在执行")
            elif mission["state"] == status.COMPLETED:
                blockers.append("上一次任务已完成，需重启任务程序")
            elif mission["state"] == status.ABORTED:
                blockers.append("上一次任务已中止，需重启任务程序")
            elif mission["state"] != status.READY:
                blockers.append("任务程序尚未就绪")
        if not start_channel:
            blockers.append("启动服务不可用")
        if not arms_ready:
            blockers.append("机械臂 RCM 状态未就绪")

        return {
            "camera": camera,
            "mission": mission,
            "systems": {
                "task_program": task_online,
                "start_channel": start_channel,
                "perception": scene_state["valid"],
                "camera": camera["online"],
                "arms_ready": arms_ready,
            },
            "scene": scene_state,
            "arms": arms,
            "calibration": {
                "loaded": target is not None,
                "path": self._target_path,
                "message": target_error or "标定已载入",
            },
            "estop": {
                "latched": estop_latched,
                "time": estop_time,
                "acknowledgements": {
                    side: arms[side]["estop_ack"] for side in self.SIDES
                },
            },
            "can_start": not blockers,
            "start_blockers": blockers,
        }

    # --------------------------------------------------------------- actions

    def start_mission(self, timeout_sec: float = 10.0):
        """Ask the executor to start, and report what it decided.

        A Trigger rather than a Bool publish: publishing into the void with no
        executor listening looks exactly like success. The response carries the
        executor's own preflight result, which is the only authoritative answer.
        """
        with self._lock:
            if self._estop_latched:
                return False, "急停已锁定，请检查机械臂并重启 dashboard"
        if not self._start_client.service_is_ready():
            if not self._start_client.wait_for_service(timeout_sec=2.0):
                return False, "启动服务不可用；请确认 lesion_autocut 已启动"
        future = self._start_client.call_async(Trigger.Request())
        deadline = time.monotonic() + timeout_sec
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        if not future.done():
            return False, "启动服务在 10 s 内没有响应"
        try:
            response = future.result()
        except Exception as error:  # pragma: no cover - transport failure
            return False, f"启动服务调用失败：{error}"
        if response is None:
            return False, "启动服务没有返回结果"
        return bool(response.success), str(response.message)

    def emergency_stop(self):
        with self._lock:
            self._estop_latched = True
            self._estop_time = time.time()
        cancel = Bool()
        cancel.data = True
        self._cancel_pub.publish(cancel)
        stop = Bool()
        stop.data = True
        driver_stop = Empty()
        estop = Stop()
        estop.state = True
        for side in self.SIDES:
            self._rcm_stop_pubs[side].publish(stop)
            self._driver_stop_pubs[side].publish(driver_stop)
            self._driver_estop_pubs[side].publish(estop)
        self.get_logger().warning("已发送取消、RCM 停止与硬件急停命令")
        return {
            "accepted": True,
            "message": "已发送任务取消、RCM 停止和机械臂急停命令；请确认控制器反馈",
        }


def make_handler(node, page):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, _format, *_args):
            return

        def _send(self, code, payload, content_type="application/json; charset=utf-8"):
            body = (
                payload
                if isinstance(payload, bytes)
                else json.dumps(payload, ensure_ascii=False, allow_nan=False).encode("utf-8")
            )
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self._send(200, page, "text/html; charset=utf-8")
            elif self.path == "/api/state":
                self._send(200, node.state())
            elif self.path == "/camera.mjpg":
                self._stream_camera()
            else:
                self._send(404, {"error": "not found"})

        def _stream_camera(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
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
            if self.path == "/api/start":
                accepted, message = node.start_mission()
                self._send(
                    202 if accepted else 409,
                    {"accepted": accepted, "message": message},
                )
            elif self.path == "/api/estop":
                self._send(202, node.emergency_stop())
            else:
                self._send(404, {"error": "not found"})

    return Handler


def main(args=None):
    rclpy.init(args=args)
    node = LesionDashboard()
    server = None
    try:
        share = get_package_share_directory("mis_lesion_task")
        with open(os.path.join(share, "web", "lesion_dashboard.html"), "rb") as page_file:
            page = page_file.read()
        server = ThreadingHTTPServer((node._host, node._port), make_handler(node, page))
        server.daemon_threads = True
        threading.Thread(target=server.serve_forever, daemon=True).start()
        node.get_logger().info(
            f"病灶任务监控已启动：http://{node._host}:{node._port}"
        )
        rclpy.spin(node)
    except (OSError, ValueError) as error:
        node.get_logger().fatal(f"监控页面启动失败：{error}")
        return 1
    except KeyboardInterrupt:
        pass
    finally:
        if server is not None:
            server.shutdown()
            server.server_close()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
