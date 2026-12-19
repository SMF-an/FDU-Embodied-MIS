"""Arm motion primitives for the lesion task.

One node owns the ROS interfaces for both arms and exposes blocking helpers:
``move_to_point`` walks the tip to a world point under the RCM constraint, and
``gripper`` drives the SCS215 servo. The blocking helpers assume the caller is
spinning this node on another thread, which is what both programs do.
"""

from __future__ import annotations

import math
import os
import threading
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped, PoseStamped
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty

from . import geometry, status

# Fallback step sizes when the RCM demo reports no per-command limit. They are
# deliberately half of the values the dual real launch configures.
DEFAULT_STEP_ANGLE_RAD = math.radians(5.0)
DEFAULT_STEP_RADIUS_M = 0.008

# The demo reclassifies a goal within this angle of the current axis as pure
# axial motion and projects it onto the current axis, so the lateral part of any
# smaller move is silently dropped (rm65_rcm_demo.cpp:829-842).
AXIAL_CLASSIFICATION_RAD = geometry.AXIAL_CLASSIFICATION_RAD

# Fixed by the RCM demo and not configurable from the launch.
RCM_TOLERANCE_M = geometry.RCM_TOLERANCE_M

# Hard stop on how many single commands one move may take, on top of the
# per-command timeout. Reaching it means the loop is not converging.
MAX_STEPS_PER_MOVE = 64


def _numeric_value(parameter_value):
    """Return a parameter's value as a float, whichever numeric type it carries.

    The launch declares these as floats, but a node that declares them itself
    would make them integers, and reading the wrong field would silently yield
    0.0 -- which this code reads as "no limit configured".
    """
    for field in ("double_value", "integer_value"):
        value = getattr(parameter_value, field, None)
        if value:
            return float(value)
    return None


class ArmState:
    __slots__ = ("pose", "pose_at", "rcm", "rcm_at", "busy", "busy_at")

    def __init__(self) -> None:
        self.pose = None
        self.pose_at = 0.0
        self.rcm = None
        self.rcm_at = 0.0
        self.busy = False
        self.busy_at = 0.0


class MotionError(RuntimeError):
    """Raised when a move cannot be completed; the caller should stop both arms."""


class LesionTaskNode(Node):
    SIDES = ("left", "right")

    def __init__(self, node_name: str = "lesion_task") -> None:
        super().__init__(node_name)
        self.declare_parameter("state_timeout_sec", 2.0)
        self.declare_parameter("motion_start_timeout_sec", 2.0)
        self.declare_parameter("motion_timeout_sec", 60.0)
        self.declare_parameter("control_retries", 3)
        self.declare_parameter("start_service", "/lesion/start")
        self.declare_parameter("cancel_topic", "/lesion/cancel")
        self.declare_parameter("status_topic", "/lesion/status")
        self._state_timeout = float(self.get_parameter("state_timeout_sec").value)
        self._motion_start_timeout = float(
            self.get_parameter("motion_start_timeout_sec").value
        )
        self._motion_timeout = float(self.get_parameter("motion_timeout_sec").value)
        self._control_retries = int(self.get_parameter("control_retries").value)
        self.start_service_name = str(self.get_parameter("start_service").value)
        self.cancel_topic_name = str(self.get_parameter("cancel_topic").value)
        self.status_topic_name = str(self.get_parameter("status_topic").value)

        self._lock = threading.Lock()
        self._state = {side: ArmState() for side in self.SIDES}
        self._target_pubs = {}
        self._stop_pubs = {}
        self._drag_pubs = {}
        self._grippers = {}
        self._gripper_error = ""
        self._servo_ports = {}
        self._steps = {}
        self._drag_results = {}
        self._cancel = status.CancellationFlag()

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        for side in self.SIDES:
            root = f"/{side}_arm/rcm_demo"
            self._target_pubs[side] = self.create_publisher(
                PoseStamped, f"{root}/web_target", 10
            )
            self._stop_pubs[side] = self.create_publisher(Bool, f"{root}/stop", 10)
            self.create_subscription(
                PoseStamped,
                f"{root}/current_tool_pose",
                lambda message, arm=side: self._on_pose(arm, message),
                10,
            )
            self.create_subscription(
                PointStamped,
                f"{root}/rcm_point",
                lambda message, arm=side: self._on_rcm(arm, message),
                10,
            )
            self.create_subscription(
                Bool,
                f"{root}/motion_busy",
                lambda message, arm=side: self._on_busy(arm, message),
                latched,
            )

            driver = f"/{side}_arm/rm_driver"
            self._drag_pubs[side] = {
                "start": self.create_publisher(
                    Empty, f"{driver}/start_drag_teach_cmd", 10
                ),
                "stop": self.create_publisher(Empty, f"{driver}/stop_drag_teach_cmd", 10),
            }
            for operation in ("start", "stop"):
                self.create_subscription(
                    Bool,
                    f"{driver}/{operation}_drag_teach_result",
                    lambda message, arm=side, name=operation: self._on_drag_result(
                        arm, name, message
                    ),
                    10,
                )

        self.create_subscription(Bool, self.cancel_topic_name, self._on_cancel, 10)

    # ------------------------------------------------------------------ state

    def _on_pose(self, side, message) -> None:
        with self._lock:
            self._state[side].pose = message
            self._state[side].pose_at = time.monotonic()

    def _on_rcm(self, side, message) -> None:
        with self._lock:
            self._state[side].rcm = message
            self._state[side].rcm_at = time.monotonic()

    def _on_busy(self, side, message) -> None:
        with self._lock:
            self._state[side].busy = bool(message.data)
            self._state[side].busy_at = time.monotonic()

    def is_idle(self, side: str) -> bool:
        with self._lock:
            state = self._state[side]
            return (
                not state.busy
                and state.pose is not None
                and time.monotonic() - state.pose_at <= self._state_timeout
            )

    def wait_until_idle(self, side: str, timeout_sec: float = 30.0) -> None:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if self.is_idle(side):
                return
            time.sleep(0.05)
        raise MotionError(f"{side} 臂在 {timeout_sec:.0f} s 内没有空闲下来")

    # ----------------------------------------------------------- cancellation

    def request_cancel(self) -> None:
        """Ask the running sequence to stop before its next instruction."""
        self._cancel.request()

    def _on_cancel(self, message) -> None:
        if message.data:
            self.get_logger().warning(
                f"收到 {self.cancel_topic_name} 取消请求；序列将在下一条指令前停止"
            )
            self.request_cancel()

    def reset_cancel(self) -> None:
        self._cancel.reset()

    @property
    def cancel_requested(self) -> bool:
        return bool(self._cancel)

    def check_cancelled(self) -> None:
        """Raise if a stop was requested.

        ``rcm_demo/stop`` on its own is not enough to abort the script: that
        callback only calls ``move_group_->stop()``, it does not latch, and it
        does not stop the next ``web_target`` from being sent. Without this
        check the sequence would keep commanding an arm that has been stopped
        until each move times out.
        """
        if self._cancel:
            raise MotionError("收到取消请求，已停止发送后续指令")

    def snapshot(self, side: str):
        """Return fresh ``(tip_position, quaternion, rcm_point)`` or raise.

        Rejects a tip whose axis does not pass within ``RCM_TOLERANCE_M`` of the
        pivot, because the demo would refuse to plan from such a pose and the
        failure would otherwise show up much later as a rejected target.
        """
        with self._lock:
            state = self._state[side]
            now = time.monotonic()
            if state.pose is None or state.rcm is None:
                raise MotionError(f"{side} 臂还没有 /rcm_demo 位姿或 RCM 点，先启动双臂节点")
            if now - state.pose_at > self._state_timeout:
                raise MotionError(f"{side} 臂 current_tool_pose 超过 {self._state_timeout:.0f} s 未更新")
            if now - state.rcm_at > self._state_timeout:
                raise MotionError(f"{side} 臂 rcm_point 超过 {self._state_timeout:.0f} s 未更新")
            if state.busy:
                raise MotionError(f"{side} 臂正在运动，不能设置新目标")
            pose, rcm = state.pose, state.rcm

        position = pose.pose.position
        tip = (position.x, position.y, position.z)
        orientation = pose.pose.orientation
        quaternion = geometry.normalize_quaternion(
            (orientation.x, orientation.y, orientation.z, orientation.w)
        )
        rcm_point = (rcm.point.x, rcm.point.y, rcm.point.z)
        geometry.require_finite(tip, "current tip")
        geometry.require_finite(rcm_point, "RCM point")

        axis = geometry.tool_axis_from_quaternion(quaternion)
        to_tip = geometry.subtract(tip, rcm_point)
        axial = geometry.dot(to_tip, axis)
        error = geometry.norm(geometry.subtract(to_tip, geometry.scale(axis, axial)))
        if error > RCM_TOLERANCE_M:
            raise MotionError(
                f"{side} 臂当前尖端偏离 RCM 轴线 {error * 1000.0:.1f} mm，"
                f"超过 {RCM_TOLERANCE_M * 1000.0:.0f} mm，请先重新标定 RCM"
            )
        return tip, quaternion, rcm_point

    def rcm_points(self) -> dict:
        """Return the live RCM points keyed by side, skipping any not yet seen."""
        points = {}
        with self._lock:
            for side in self.SIDES:
                message = self._state[side].rcm
                if message is not None:
                    points[side] = (message.point.x, message.point.y, message.point.z)
        return points

    # ------------------------------------------------------------- drag teach

    def _on_drag_result(self, side, operation, message) -> None:
        with self._lock:
            event = self._drag_results.get((side, operation))
        if event is not None:
            event["value"] = bool(message.data)
            event["event"].set()

    def set_drag_teach(self, side: str, enable: bool, timeout_sec: float = 5.0) -> None:
        """Start or stop hand-guided dragging and wait for the driver to confirm."""
        operation = "start" if enable else "stop"
        event = {"event": threading.Event(), "value": None}
        with self._lock:
            self._drag_results[(side, operation)] = event
        try:
            self._drag_pubs[side][operation].publish(Empty())
            if not event["event"].wait(timeout_sec):
                raise MotionError(
                    f"等待 {side} 臂 {operation} 手扶拖动响应超时；"
                    "请确认 rm_driver 已启动，且没有其他程序在占用示教模式"
                )
            if not event["value"]:
                raise MotionError(f"{side} 臂驱动拒绝 {operation} 手扶拖动命令")
        finally:
            with self._lock:
                self._drag_results.pop((side, operation), None)

    # ----------------------------------------------------------------- limits

    def read_step_limits(self, side: str, timeout_sec: float = 3.0):
        """Read the RCM demo's per-command limits and return half of each as a step.

        The demo rejects a tilt beyond ``max_rcm_rotation_deg`` outright, so the
        scripted caller has to split its own moves; reading the live values keeps
        that split correct if the launch is retuned. A limit of 0 means the demo
        does not cap that axis, so the conservative default is used instead.
        """
        service = f"/{side}_arm/rm65_rcm_demo/get_parameters"
        client = self.create_client(GetParameters, service)
        limits = None
        try:
            if client.wait_for_service(timeout_sec=timeout_sec):
                request = GetParameters.Request()
                request.names = ["max_rcm_rotation_deg", "max_rcm_insertion_m"]
                future = client.call_async(request)
                deadline = time.monotonic() + timeout_sec
                while not future.done() and time.monotonic() < deadline:
                    time.sleep(0.05)
                if future.done() and future.result() is not None:
                    values = [_numeric_value(value) for value in future.result().values]
                    if len(values) == 2 and all(value is not None for value in values):
                        limits = values
        except Exception as error:  # pragma: no cover - hardware dependent
            self.get_logger().warning(f"读取 {side} 臂 RCM 限幅失败：{error}")
        finally:
            self.destroy_client(client)

        if limits is None:
            self.get_logger().warning(
                f"未能读取 {side} 臂的 max_rcm_rotation_deg/max_rcm_insertion_m，"
                f"改用保守步长 {math.degrees(DEFAULT_STEP_ANGLE_RAD):.1f} 度 / "
                f"{DEFAULT_STEP_RADIUS_M * 1000.0:.0f} mm"
            )
            rotation_limit, insertion_limit = 0.0, 0.0
        else:
            rotation_limit, insertion_limit = limits

        step_angle = (
            math.radians(rotation_limit) / 2.0 if rotation_limit > 0.0 else DEFAULT_STEP_ANGLE_RAD
        )
        step_radius = (
            insertion_limit / 2.0 if insertion_limit > 0.0 else DEFAULT_STEP_RADIUS_M
        )
        self._steps[side] = (step_angle, step_radius)
        self.get_logger().info(
            f"{side} 臂步长：{math.degrees(step_angle):.2f} 度 / {step_radius * 1000.0:.1f} mm "
            f"（RCM 限幅 {rotation_limit:.2f} 度 / {insertion_limit * 1000.0:.1f} mm）"
        )
        return step_angle, step_radius

    # --------------------------------------------------------------- commands

    def _publish_target(self, side: str, position, quaternion) -> None:
        target = PoseStamped()
        target.header.frame_id = "world"
        target.header.stamp = self.get_clock().now().to_msg()
        target.pose.position.x, target.pose.position.y, target.pose.position.z = position
        (
            target.pose.orientation.x,
            target.pose.orientation.y,
            target.pose.orientation.z,
            target.pose.orientation.w,
        ) = quaternion
        self._target_pubs[side].publish(target)

    def _wait_for_motion(self, side: str) -> None:
        """Wait for one accepted target to start and finish.

        A target the demo rejects never raises ``motion_busy``, so silence is
        treated as a rejection rather than waited on indefinitely.
        """
        started = time.monotonic()
        saw_busy = False
        while time.monotonic() - started < self._motion_timeout:
            # Checked here as well as in _command so that an emergency stop
            # during a long motion aborts it at once instead of waiting out the
            # full timeout against an arm that has already been stopped.
            self.check_cancelled()
            with self._lock:
                busy = self._state[side].busy
                busy_at = self._state[side].busy_at
            if busy:
                saw_busy = True
            elif saw_busy:
                return
            elif time.monotonic() - started > self._motion_start_timeout:
                raise MotionError(
                    f"{side} 臂在 {self._motion_start_timeout:.0f} s 内没有开始运动，目标被拒绝。"
                    "常见原因：单次倾转超过 max_rcm_rotation_deg、尖端半径越界、"
                    "尖端距 RCM 不足 20 mm 时被锁定只允许轴向进退，"
                    "或 rcm_demo 节点的交互目标尚未初始化"
                )
            if time.monotonic() - busy_at > self._state_timeout:
                raise MotionError(f"{side} 臂 motion_busy 超过 {self._state_timeout:.0f} s 未更新")
            time.sleep(0.05)
        raise MotionError(f"{side} 臂单次运动超过 {self._motion_timeout:.0f} s 未结束")

    def _command(self, side: str, axis, radius: float, rcm_point, quaternion,
                 roll_rad: float) -> None:
        """Command the tip to ``rcm + radius*axis`` and wait for it to arrive."""
        self.check_cancelled()
        point = geometry.add(rcm_point, geometry.scale(axis, radius))
        try:
            position, orientation = geometry.rcm_pose(rcm_point, point, quaternion, roll_rad)
        except ValueError as error:
            raise MotionError(f"{side} 臂目标非法：{error}") from error
        self._publish_target(side, position, orientation)
        self._wait_for_motion(side)

    def move_to_point(self, side: str, target_point, roll_rad: float = 0.0,
                      tolerance_m: float = 0.002) -> float:
        """Walk the tip to ``target_point`` and return the residual error in metres.

        The move is done in two phases, re-reading the live pose and re-planning
        before every single command:

        1. tilt at constant radius until the tool axis points at the target;
        2. insert along that axis until the tip reaches the target radius.

        Splitting it this way, rather than interpolating tilt and radius
        together, is what makes the final placement exact. The demo rejects a
        tilt larger than its per-command limit, so both phases step by at most
        ``step_angle`` / ``step_radius``. And because the last tilt leaves the
        axis exactly on the ray, the insertion that follows is pure axial --
        the one class of move the demo executes without approximation.
        """
        step_angle, step_radius = self._steps.get(side) or self.read_step_limits(side)
        residual = float("inf")
        history = []

        for attempt in range(1, self._control_retries + 1):
            tip, quaternion, rcm_point = self.snapshot(side)
            residual = geometry.distance(tip, target_point)
            if residual <= tolerance_m:
                return residual

            radial = geometry.subtract(target_point, rcm_point)
            goal_radius = geometry.norm(radial)
            if goal_radius < geometry.MIN_TOOL_RADIUS_M or goal_radius > geometry.MAX_TOOL_RADIUS_M:
                raise MotionError(
                    f"{side} 臂目标点半径 {goal_radius:.4f} m 不在 "
                    f"[{geometry.MIN_TOOL_RADIUS_M}, {geometry.MAX_TOOL_RADIUS_M}] m 内"
                )
            goal_axis = geometry.scale(radial, 1.0 / goal_radius)
            current_axis = geometry.tool_axis_from_quaternion(quaternion)
            current_radius = geometry.dot(geometry.subtract(tip, rcm_point), current_axis)

            # A goal this close to the current axis cannot be reached laterally:
            # the demo will project it and drop the offset. That bounds how well
            # this particular move can ever land, so the tolerance has to allow
            # for it or the loop would retry an unreachable target forever.
            lateral_angle = math.acos(
                max(-1.0, min(1.0, geometry.dot(current_axis, goal_axis)))
            )
            floor = 0.0
            if lateral_angle < AXIAL_CLASSIFICATION_RAD:
                floor = goal_radius * math.sin(lateral_angle) + 0.0002
                self.get_logger().warning(
                    f"{side} 臂本次横向夹角仅 {math.degrees(lateral_angle):.2f} 度，"
                    f"低于 rcm_demo 的 0.5 度轴向归类阈值，横向分量会被吞掉；"
                    f"本次可达精度放宽到 {max(tolerance_m, floor) * 1000.0:.1f} mm"
                )
            budget = max(tolerance_m, floor)

            self.get_logger().info(
                f"{side} 臂 → ({target_point[0]:.4f}, {target_point[1]:.4f}, "
                f"{target_point[2]:.4f})，剩余 {residual * 1000.0:.1f} mm"
            )

            for phase in ("tilt", "insert"):
                for _ in range(MAX_STEPS_PER_MOVE):
                    tip, quaternion, rcm_point = self.snapshot(side)
                    if geometry.distance(tip, target_point) <= budget:
                        break
                    axis = geometry.tool_axis_from_quaternion(quaternion)
                    radius = geometry.dot(geometry.subtract(tip, rcm_point), axis)
                    if phase == "tilt":
                        step_axis = geometry.step_toward(axis, goal_axis, step_angle)
                        step_radius = radius
                        if geometry.norm(geometry.subtract(step_axis, goal_axis)) < 1e-12:
                            # The axis is on the ray, so the insert phase takes
                            # over; a command here would be a no-op.
                            break
                        self._command(side, step_axis, step_radius, rcm_point, quaternion, 0.0)
                    else:
                        step_radius = geometry.clamp_toward(radius, goal_radius, step_radius)
                        if step_radius < geometry.MIN_TOOL_RADIUS_M:
                            raise MotionError(
                                f"{side} 臂中途半径 {step_radius:.4f} m 会掉进 "
                                f"{geometry.MIN_TOOL_RADIUS_M} m 的初始化锁定区"
                            )
                        arrived = abs(step_radius - goal_radius) < 1e-12
                        self._command(
                            side,
                            goal_axis,
                            step_radius,
                            rcm_point,
                            quaternion,
                            roll_rad if arrived else 0.0,
                        )
                        if arrived:
                            break
                else:
                    raise MotionError(
                        f"{side} 臂 {phase} 阶段超过 {MAX_STEPS_PER_MOVE} 步仍未接近目标，"
                        "已停止以免继续空转"
                    )

            tip, _, _ = self.snapshot(side)
            residual = geometry.distance(tip, target_point)
            history.append(f"第 {attempt} 轮后剩余 {residual * 1000.0:.1f} mm")
            if residual <= tolerance_m:
                return residual

        raise MotionError(
            f"{side} 臂在 {self._control_retries} 轮内没有到达目标点，"
            f"剩余 {residual * 1000.0:.1f} mm（{'；'.join(history)}），"
            f"容差 {tolerance_m * 1000.0:.1f} mm"
        )

    def move_along_axis(self, side: str, direction_axis, distance_m: float,
                        tolerance_m: float = 0.002) -> float:
        """Move the tip ``distance_m`` along its own ray (pure insertion)."""
        tip, _, _ = self.snapshot(side)
        target_point = geometry.add(
            tip, geometry.scale(geometry.normalize_vector(direction_axis), distance_m)
        )
        return self.move_to_point(side, target_point, tolerance_m=tolerance_m)

    def stop(self, side: str) -> None:
        message = Bool()
        message.data = True
        self._stop_pubs[side].publish(message)

    def stop_all(self) -> None:
        for side in self.SIDES:
            try:
                self.stop(side)
            except Exception:  # pragma: no cover - best effort during shutdown
                pass

    # ---------------------------------------------------------------- gripper

    @property
    def gripper_error(self) -> str:
        """Why the last ``connect_grippers`` failed, or an empty string."""
        return self._gripper_error

    def connect_grippers(self) -> bool:
        """Open both SCS215 ports. Returns False (with a reason) if unavailable."""
        try:
            from rm_rcm_web_teleop.dual_server import ServoController

            config_path = os.path.join(
                get_package_share_directory("rm_rcm_web_teleop"), "config", "scs215.yaml"
            )
            import yaml

            with open(config_path, "r", encoding="utf-8") as stream:
                servo_config = yaml.safe_load(stream)
            self._servo_ports = {
                side: str(servo_config["servos"][side].get("port", ""))
                for side in self.SIDES
            }
            self._grippers = {
                side: ServoController(servo_config["servos"][side]) for side in self.SIDES
            }
        except Exception as error:
            self._gripper_error = str(error)
            return False
        failures = [
            f"{side}: {controller.message}"
            for side, controller in self._grippers.items()
            if not controller.connected
        ]
        if failures:
            self._gripper_error = "; ".join(failures)
            return False
        return True

    def gripper(self, side: str, action: str, settle_sec: float = 0.0) -> None:
        """Command the gripper and wait out the servo travel.

        ``set_grip`` only writes a target position and returns
        (dual_server.py:90-115) -- there is no position or force read-back, so
        the only way to know the jaws have moved is to wait. Skipping the wait
        sends the next command mid-stroke, which for the scissors means the
        blade never closes on the tissue.
        """
        if action not in ("open", "close"):
            raise ValueError(f"unsupported gripper action: {action}")
        controller = self._grippers.get(side)
        if controller is None:
            raise MotionError(
                f"{side} 夹爪未连接（{self._gripper_error or '未初始化'}）；"
                "请确认没有其他程序占用串口，且 ftservo-python-sdk 已安装"
            )
        success, message = controller.set_grip(action)
        if not success:
            raise MotionError(f"{side} 夹爪 {action} 失败：{message}")
        self.get_logger().info(f"{side} 夹爪 {action}：{message}")
        if settle_sec > 0.0:
            self.get_logger().info(f"{side} 夹爪等待 {settle_sec:.1f} s 走完行程")
            time.sleep(settle_sec)

    def gripper_status(self) -> dict:
        """Per-side SCS215 state, for the dashboard to display.

        This process owns the serial ports, so it -- not the page -- is what
        reports whether they work. A second process opening the same tty would
        share one input queue with this one, and the SCS215 status packet is
        fixed-length with the same servo id, so neither process could tell its
        own replies from the other's.
        """
        result = {}
        for side in self.SIDES:
            controller = self._grippers.get(side)
            if controller is None:
                result[side] = {
                    "connected": False,
                    "port": self._servo_ports.get(side, ""),
                    "message": self._gripper_error or "尚未连接",
                }
            else:
                result[side] = {
                    "connected": bool(getattr(controller, "connected", False)),
                    "port": self._servo_ports.get(side, ""),
                    "message": str(getattr(controller, "message", "")),
                }
        return result

    def release_grippers(self) -> None:
        for controller in self._grippers.values():
            try:
                controller.close()
            except Exception:  # pragma: no cover - best effort during shutdown
                pass
        self._grippers = {}
