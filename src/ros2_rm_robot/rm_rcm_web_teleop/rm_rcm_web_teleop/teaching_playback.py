#!/usr/bin/env python3
"""Replay accepted dual-arm RCM targets recorded by the web teleop server."""

import json
import os
import glob
import time
import copy

import yaml

from ament_index_python.packages import get_package_share_directory
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from sensor_msgs.msg import JointState
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import Bool, String, UInt64

from .dual_server import ServoController
from .post_replay import pose_errors, pose_reached, sequence_steps
from .relative_playback import (
    axial_preparation_target, pose_geometry, rcm_point, translate_teaching,
    trim_initial_motion,
)


class RcmTeachingPlayback(Node):
    SIDES = ("left", "right")

    def __init__(self):
        super().__init__("rcm_teaching_playback")
        self.declare_parameter("file", "")
        self.declare_parameter("speed", 1.0)
        self.declare_parameter("busy_timeout_sec", 30.0)
        self.declare_parameter("start_pose_timeout_sec", 120.0)
        self.declare_parameter("motion_start_timeout_sec", 2.0)
        self.declare_parameter("pause_limit_sec", 10.0)
        self.declare_parameter("relative_rcm", False)
        self.declare_parameter("rcm_timeout_sec", 5.0)
        self.declare_parameter("rcm_stale_timeout_sec", 3.0)
        self.declare_parameter("post_replay_sequence", False)
        self.declare_parameter("gripper_timeout_sec", 10.0)
        self._relative = bool(self.get_parameter("relative_rcm").value)
        self._post_sequence = bool(self.get_parameter("post_replay_sequence").value)
        self._stop_requested = False
        self._rcms = {}
        self._rcm_received = {}
        self._rcm_snapshot = None
        self._poses = {}
        self._pose_received = {}
        self._busy_received = set()
        self._motion_requested = False
        self._pending_motion = {}
        self._motion_results = {}
        self._last_motion_id = 0
        self._result_subs = {}
        self._pubs = {
            side: self.create_publisher(
                PoseStamped, f"/{side}_arm/rcm_demo/playback_target", 10
            ) for side in self.SIDES
        }
        self._start_pubs = {
            side: self.create_publisher(
                JointState, f"/{side}_arm/rcm_demo/playback_start_joints", 10
            ) for side in self.SIDES if not self._relative
        }
        self._stop_pubs = {
            side: self.create_publisher(Bool, f"/{side}_arm/rcm_demo/stop", 10)
            for side in self.SIDES
        }
        self._start_results = {side: None for side in self.SIDES}
        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._busy = {side: False for side in self.SIDES}
        config_path = os.path.join(
            get_package_share_directory("rm_rcm_web_teleop"), "config", "scs215.yaml"
        )
        with open(config_path, "r", encoding="utf-8") as stream:
            servo_config = yaml.safe_load(stream)
        self._grippers = {
            side: ServoController(servo_config["servos"][side])
            for side in self.SIDES
        }
        for side in self.SIDES:
            self._result_subs[side] = self.create_subscription(
                String, f"/{side}_arm/rcm_demo/playback_result",
                lambda message, arm=side: self._on_motion_result(arm, message),
                QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           reliability=ReliabilityPolicy.RELIABLE),
            )
            self.create_subscription(
                Bool, f"/{side}_arm/rcm_demo/stop", self._on_stop, 10,
            )
            self.create_subscription(
                PoseStamped, f"/{side}_arm/rcm_demo/current_tool_pose",
                lambda message, arm=side: self._on_pose(arm, message), 10,
            )
            self.create_subscription(
                Bool,
                f"/{side}_arm/rcm_demo/motion_busy",
                lambda message, arm=side: self._on_busy(arm, message),
                qos,
            )
            self.create_subscription(
                PointStamped, f"/{side}_arm/rcm_demo/rcm_point",
                lambda message, arm=side: self._on_rcm(arm, message), 10,
            )
            self.create_subscription(
                UInt64,
                f"/{side}_arm/rcm_demo/playback_start_result",
                lambda message, arm=side: self._start_results.__setitem__(arm, message.data),
                qos,
            )

    def _on_busy(self, side, message):
        self._busy[side] = message.data
        self._busy_received.add(side)

    def _on_motion_result(self, side, message):
        try:
            request, status, detail = message.data.split("|", 2)
            request_id = int(request)
        except (ValueError, AttributeError):
            return
        if request_id != self._pending_motion.get(side):
            return
        if status not in {"accepted", "succeeded", "rejected", "planning_failed",
                          "execution_failed", "cancelled", "exception"}:
            return
        previous = self._motion_results.get(side)
        if previous is None or previous[0] == "accepted":
            self._motion_results[side] = (status, detail)

    def send_motion(self, side, action):
        deadline = time.monotonic() + float(self.get_parameter("rcm_timeout_sec").value)
        while (self._pubs[side].get_subscription_count() == 0 or
               self.count_publishers(f"/{side}_arm/rcm_demo/playback_result") == 0):
            if time.monotonic() >= deadline:
                raise TimeoutError(f"{side} 回放结果接口未就绪，请构建并重启 rm65_rcm_demo")
            self.spin_checked()
        target = self.make_target(action)
        stamp = target.header.stamp
        request_id = max((int(stamp.sec) << 32) | int(stamp.nanosec), self._last_motion_id + 1)
        if (request_id & 0xffffffff) >= 1_000_000_000:
            request_id = ((request_id >> 32) + 1) << 32
        self._last_motion_id = request_id
        target.header.stamp.sec = request_id >> 32
        target.header.stamp.nanosec = request_id & 0xffffffff
        self._pending_motion[side] = request_id
        self._motion_results.pop(side, None)
        self._motion_requested = True
        self._pubs[side].publish(target)

    def _on_stop(self, message):
        if message.data:
            self._stop_requested = True

    def _on_pose(self, side, message):
        self._poses[side] = {
            "frame_id": message.header.frame_id,
            "position": {key: getattr(message.pose.position, key) for key in "xyz"},
            "orientation": {key: getattr(message.pose.orientation, key) for key in "xyzw"},
        }
        self._pose_received[side] = time.monotonic()

    def _on_rcm(self, side, message):
        self._rcms[side] = {
            "frame_id": message.header.frame_id,
            "position": {"x": message.point.x, "y": message.point.y, "z": message.point.z},
        }
        self._rcm_received[side] = time.monotonic()

    def spin_checked(self):
        rclpy.spin_once(self, timeout_sec=0.05)
        if self._stop_requested:
            raise RuntimeError("收到停止请求，取消回放及续接动作")
        if not rclpy.ok():
            raise RuntimeError("ROS shutdown during playback")
        if self._rcm_snapshot is not None:
            for side in self.SIDES:
                age = time.monotonic() - self._rcm_received[side]
                if age > float(self.get_parameter("rcm_stale_timeout_sec").value):
                    raise RuntimeError(f"{side} RCM state is stale")
                if self._rcms[side] != self._rcm_snapshot[side]:
                    raise RuntimeError(f"{side} RCM changed during playback")

    def wait_for_controller_state(self):
        deadline = time.monotonic() + float(self.get_parameter("rcm_timeout_sec").value)
        while time.monotonic() < deadline:
            self.spin_checked()
            if all(
                side in self._rcms and side in self._busy_received
                and side in self._poses
                and time.monotonic() - self._pose_received[side] <= 1.0
                and time.monotonic() - self._rcm_received[side] <= 1.0
                and not self._busy[side]
                and self._pubs[side].get_subscription_count() > 0
                and self.count_publishers(f"/{side}_arm/rcm_demo/playback_result") > 0
                for side in self.SIDES
            ):
                break
        else:
            raise TimeoutError("等待双臂空闲、RCM 状态和回放结果接口超时；请构建并重启 rm65_rcm_demo")
        for point in self._rcms.values():
            rcm_point(point)
        self._rcm_snapshot = copy.deepcopy(self._rcms)

    def prepare_post_sequence(self, actions):
        self._end_targets = {
            action["arm"]: action for action in actions if action.get("type") != "gripper"
        }
        if set(self._end_targets) != set(self.SIDES):
            raise ValueError("续接动作需要轨迹包含左右臂运动目标")
        sequence_steps(self._end_targets, self._rcm_snapshot)

    def prepare_relative(self, actions):
        self.wait_for_controller_state()
        self._start_poses, actions = translate_teaching(
            self._start_poses, actions, self._recorded_rcms, self._rcms
        )
        self._rcm_snapshot = dict(self._rcms)
        actions, skipped, motion_sides = trim_initial_motion(actions, self._rcm_snapshot)
        if self._post_sequence:
            self.prepare_post_sequence(actions)
        for side in self.SIDES:
            if side in motion_sides:
                axial_preparation_target(self._poses[side], self._rcm_snapshot[side])
                self.get_logger().info(f"{side} 臂跳过开头 {skipped[side]} 个浅插入运动目标")
        for side in self.SIDES:
            if side in motion_sides:
                self.prepare_axial(side)
        return actions

    def fresh_pose(self, side):
        if time.monotonic() - self._pose_received.get(side, 0.0) > 1.0:
            raise RuntimeError(f"{side} 当前位姿已过期，停止执行")
        return self._poses[side]

    def confirm_target(self, side, target):
        completed_at = time.monotonic()
        deadline = completed_at + float(self.get_parameter("busy_timeout_sec").value)
        next_report = completed_at + 1.0
        while time.monotonic() < deadline:
            self.spin_checked()
            if self._pose_received.get(side, 0.0) <= completed_at or self._busy[side]:
                continue
            pose = self.fresh_pose(side)
            if pose_reached(pose, target):
                return copy.deepcopy(pose)
            if time.monotonic() >= next_report:
                self.get_logger().warn(f"{side} 等待到位：{self.target_diagnostics(side, target)}")
                next_report = time.monotonic() + 5.0
        raise TimeoutError(
            f"{side} 未实际到达目标（位置容差 1 mm，姿态容差 0.5 度）："
            f"{self.target_diagnostics(side, target)}；取消后续动作"
        )

    def target_diagnostics(self, side, target):
        pose = self._poses.get(side)
        if pose is None:
            return "尚未收到当前位姿"
        position_error, angle_error = pose_errors(pose, target)
        age = time.monotonic() - self._pose_received[side]
        return (
            f"位置误差={position_error * 1000:.3f} mm，姿态误差={angle_error:.3f} 度，"
            f"busy={self._busy[side]}，位姿接收距今={age:.3f} s，"
            f"当前坐标系={pose.get('frame_id')}，目标坐标系={target.get('frame_id')}，"
            f"当前位置={pose['position']}，目标位置={target['position']}，"
            f"当前姿态={pose['orientation']}，目标姿态={target['orientation']}"
        )

    def command_gripper(self, side, action):
        self.spin_checked()
        success, message = self._grippers[side].set_grip(action)
        if not success:
            self.get_logger().error(f"{side} gripper command failed: {message}；跳过此动作")
            return False
        deadline = time.monotonic() + float(self.get_parameter("gripper_timeout_sec").value)
        while time.monotonic() < deadline:
            self.spin_checked()
            if self._grippers[side].grip_reached(action):
                return True
        self.get_logger().error(f"{side} 夹爪 {action} 未到位；跳过此动作")
        return False

    def run_post_sequence(self):
        anchors = {side: copy.deepcopy(self._poses[side]) for side in self.SIDES}
        steps = sequence_steps(anchors, self._rcm_snapshot)
        self.get_logger().info("回放结束位姿已确认：左臂夹取一次，右臂共三次，随后闭合回撤")
        expected = copy.deepcopy(anchors)
        for index, (side, action, target) in enumerate(steps, 1):
            for arm in self.SIDES:
                self.wait_until_idle(arm)
                if not pose_reached(self.fresh_pose(arm), expected[arm]):
                    self.get_logger().error(f"{arm} 臂偏离预期保持位姿；跳过当前续接动作")
                    continue
            self.get_logger().info(f"续接 {index}/{len(steps)}：{side} {action}")
            if action != "move":
                try:
                    self.command_gripper(side, action)
                except (RuntimeError, TimeoutError) as error:
                    self.get_logger().error(f"{side} 舵机动作失败：{error}；跳过此动作")
                continue
            self.send_motion(side, target)
            try:
                motion_ok = self.wait_for_motion(side)
            except (RuntimeError, TimeoutError) as error:
                self.get_logger().error(f"{side} 续接运动失败：{error}；跳过此动作")
                continue
            if not motion_ok:
                continue
            try:
                self.confirm_target(side, target)
            except (RuntimeError, TimeoutError) as error:
                self.get_logger().error(f"{side} 续接目标未确认：{error}；跳过当前动作")
                continue
            expected[side] = target
        self.get_logger().info("两臂已回到回放结束位置，夹爪保持闭合和力矩使能")

    def prepare_axial(self, side):
        deadline = time.monotonic() + float(self.get_parameter("start_pose_timeout_sec").value)
        pivot = self._rcm_snapshot[side]
        while time.monotonic() < deadline:
            self.wait_until_idle(side)
            pose = self.fresh_pose(side)
            target = axial_preparation_target(pose, pivot)
            if target is None:
                self.get_logger().info(f"{side} 臂实际插入深度已超过 20 mm，轴向准备完成")
                return
            _, before_depth, _ = pose_geometry(pose, pivot)
            _, target_depth, _ = pose_geometry(target, pivot)
            self.send_motion(side, target)
            self.get_logger().info(
                f"{side} 轴向准备：当前 {before_depth * 1000:.3f} mm，"
                f"本步目标 {target_depth * 1000:.3f} mm"
            )
            if not self.wait_for_motion(side):
                self.get_logger().error(f"{side} 轴向准备动作失败；跳过本步并继续")
                return
            completed_at = time.monotonic()
            feedback_deadline = min(deadline, time.monotonic() + 1.0)
            after_depth = None
            while time.monotonic() < feedback_deadline:
                self.spin_checked()
                if self._pose_received[side] <= completed_at or self._busy[side]:
                    continue
                pose = self.fresh_pose(side)
                next_target = axial_preparation_target(pose, pivot)
                _, after_depth, _ = pose_geometry(pose, pivot)
                if next_target is None or after_depth - before_depth >= 0.0001:
                    self.get_logger().info(
                        f"{side} 轴向准备反馈：实际 {after_depth * 1000:.3f} mm，"
                        f"增量 {(after_depth - before_depth) * 1000:.3f} mm"
                    )
                    if next_target is None:
                        self.get_logger().info(f"{side} 臂轴向准备完成")
                        return
                    break
            else:
                if after_depth is None:
                    raise TimeoutError(f"{side} 轴向准备后未收到新的空闲位姿")
                raise RuntimeError(
                    f"{side} 轴向准备没有实际插入进展：等待反馈后仍为 "
                    f"{after_depth * 1000:.3f} mm（运动前 {before_depth * 1000:.3f} mm，"
                    f"目标 {target_depth * 1000:.3f} mm，"
                    f"增量 {(after_depth - before_depth) * 1000:.3f} mm），停止回放"
                )
        raise TimeoutError(f"{side} 轴向准备超时")

    def wait_until_idle(self, side):
        deadline = time.monotonic() + float(self.get_parameter("busy_timeout_sec").value)
        self.spin_checked()
        while self._busy[side]:
            if time.monotonic() >= deadline:
                raise TimeoutError(f"{side} arm is still busy")
            self.spin_checked()

    def load_actions(self):
        path = self.get_parameter("file").value
        if not path:
            package_share = get_package_share_directory("rm_rcm_web_teleop")
            workspace_root = os.path.dirname(
                os.path.dirname(os.path.dirname(os.path.dirname(package_share)))
            )
            candidates = glob.glob(
                os.path.join(workspace_root, "data", "sessions", "*", "trajectory.json")
            )
            if not candidates:
                raise ValueError("no recorded trajectory found in data/sessions")
            path = max(candidates, key=os.path.getmtime)
            self.get_logger().info(f"未指定文件，自动选择最新轨迹：{path}")
        else:
            path = os.path.abspath(os.path.expanduser(path))
        with open(path, "r", encoding="utf-8") as stream:
            document = json.load(stream)
        if document.get("format") != "rm_rcm_teaching_v2":
            raise ValueError("unsupported teaching file format")
        actions = document.get("actions")
        if not isinstance(actions, list) or not actions:
            raise ValueError("teaching file contains no actions")
        for action in actions:
            if action.get("arm") not in self.SIDES:
                raise ValueError("teaching action has invalid arm")
            if action.get("type") == "gripper":
                if action.get("action") not in ("open", "close"):
                    raise ValueError("teaching gripper action must be open or close")
                continue
            for key in ("position", "orientation"):
                if not isinstance(action.get(key), dict):
                    raise ValueError(f"teaching action missing {key}")
        self._start_poses = document.get("start_poses")
        self._recorded_rcms = document.get("rcm_points")
        if self._relative and (
            not self._recorded_rcms or document.get("rcm_points_stable") is not True
        ):
            raise ValueError("相对回放需要录制时固定的 rcm_points；请重新录制轨迹")
        self._start_joints = document.get("start_joints")
        if not isinstance(self._start_joints, dict):
            raise ValueError("teaching file missing start_joints; record a new v2 teaching")
        for side in self.SIDES:
            joints = self._start_joints.get(side)
            if (not isinstance(joints, dict) or
                    not isinstance(joints.get("names"), list) or
                    not isinstance(joints.get("positions"), list) or
                    len(joints["names"]) != len(joints["positions"]) or
                    len(joints["positions"]) == 0):
                raise ValueError(f"teaching {side} start joints are invalid")
        if self._start_poses is not None:
            if not isinstance(self._start_poses, dict):
                raise ValueError("teaching start_poses must be an object")
            for side in self.SIDES:
                pose = self._start_poses.get(side)
                if not isinstance(pose, dict):
                    raise ValueError(f"teaching start pose missing {side} arm")
                for key in ("position", "orientation"):
                    if not isinstance(pose.get(key), dict):
                        raise ValueError(f"teaching {side} start pose missing {key}")
        return path, actions

    def wait_for_motion(self, side):
        timeout = float(self.get_parameter("busy_timeout_sec").value)
        start_deadline = time.monotonic() + float(
            self.get_parameter("motion_start_timeout_sec").value
        )
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            self.spin_checked()
            result = self._motion_results.get(side)
            if result is not None:
                status, detail = result
                if status == "succeeded":
                    return True
                if status != "accepted":
                    self.get_logger().error(
                        f"{side} 回放目标 {self._pending_motion[side]} 失败：{status} ({detail})；跳过此动作"
                    )
                    return False
            elif time.monotonic() >= start_deadline:
                self.get_logger().error(f"{side} 回放目标未收到 accepted/最终结果确认；跳过此动作")
                return False
        self.get_logger().error(f"{side} 回放目标在 {timeout:.1f} 秒内未收到最终结果；跳过此动作")
        return False

    def wait_for_start_result(self, side, request_id, target):
        timeout = float(self.get_parameter("start_pose_timeout_sec").value)
        deadline = time.monotonic() + timeout
        next_publish = 0.0
        while rclpy.ok() and time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_publish:
                self._start_pubs[side].publish(target)
                next_publish = now + 0.25
            self.spin_checked()
            result = self._start_results[side]
            if result == request_id:
                return
            if result == (request_id | (1 << 63)):
                raise RuntimeError(f"{side} 臂起始位姿普通 MoveIt 恢复失败")
        raise TimeoutError(f"{side} 臂起始位姿恢复结果等待超时")

    def make_target(self, action):
        target = PoseStamped()
        target.header.frame_id = action.get("frame_id", "base_link")
        position = action["position"]
        orientation = action["orientation"]
        target.pose.position.x = float(position["x"])
        target.pose.position.y = float(position["y"])
        target.pose.position.z = float(position["z"])
        target.pose.orientation.x = float(orientation["x"])
        target.pose.orientation.y = float(orientation["y"])
        target.pose.orientation.z = float(orientation["z"])
        target.pose.orientation.w = float(orientation["w"])
        target.header.stamp = self.get_clock().now().to_msg()
        return target

    def replay(self, actions):
        speed = float(self.get_parameter("speed").value)
        pause_limit = float(self.get_parameter("pause_limit_sec").value)
        if not speed > 0.0:
            raise ValueError("speed must be greater than zero")
        if self._relative:
            actions = self.prepare_relative(actions)
            self.get_logger().info("相对 RCM 回放：轴向准备完成，从首个满足深度要求的记录点执行约束轨迹")
        elif self._post_sequence:
            self.wait_for_controller_state()
            self.prepare_post_sequence(actions)
        previous_time = 0.0
        replay_clock = 0.0
        replay_started = time.monotonic()
        if not self._relative and self._start_poses:
            self.get_logger().warn(
                "先用普通 MoveIt 规划移动到起始位姿（此阶段不约束途中 RCM）"
            )
            for side in self.SIDES:
                self.wait_until_idle(side)
                joints = self._start_joints[side]
                start_target = JointState()
                start_target.header.stamp = self.get_clock().now().to_msg()
                start_target.name = [str(name) for name in joints["names"]]
                start_target.position = [float(value) for value in joints["positions"]]
                request_id = (int(start_target.header.stamp.sec) << 32) | int(start_target.header.stamp.nanosec)
                self._start_results[side] = None
                self._motion_requested = True
                self._start_pubs[side].publish(start_target)
                self.get_logger().info(f"移动到 {side} 臂起始位姿")
                self.wait_for_start_result(side, request_id, start_target)
            replay_started = time.monotonic()
        for index, action in enumerate(actions, 1):
            recorded_time = float(action.get("time_sec", previous_time))
            pause = min(max(recorded_time - previous_time, 0.0), pause_limit)
            replay_clock += pause / speed
            wait = replay_started + replay_clock - time.monotonic()
            if wait > 0.0:
                if self._relative:
                    while time.monotonic() < replay_started + replay_clock:
                        self.spin_checked()
                else:
                    time.sleep(wait)
            side = action["arm"]
            self.wait_until_idle(side)
            if action.get("type") == "gripper":
                if self._post_sequence:
                    self.command_gripper(side, action["action"])
                else:
                    success, message = self._grippers[side].set_grip(action["action"])
                    if not success:
                        self.get_logger().error(f"{side} gripper command failed: {message}；跳过此动作")
                self.get_logger().info(
                    f"回放 {index}/{len(actions)}：{side} 臂舵机{action['action']}"
                )
                previous_time = recorded_time
                continue
            self.send_motion(side, action)
            self.get_logger().info(f"回放 {index}/{len(actions)}：{side} 臂")
            if not self.wait_for_motion(side):
                previous_time = recorded_time
                continue
            if self._post_sequence:
                try:
                    self.confirm_target(side, action)
                except (RuntimeError, TimeoutError) as error:
                    self.get_logger().error(f"{side} 目标到位确认失败：{error}；跳过此动作")
            previous_time = recorded_time
        if self._post_sequence:
            self.run_post_sequence()


def main(args=None):
    rclpy.init(args=args)
    node = RcmTeachingPlayback()
    try:
        path, actions = node.load_actions()
        node.get_logger().warn(
            f"开始回放 {path}，共 {len(actions)} 个动作；请确认工作区安全并准备急停"
        )
        node.replay(actions)
        node.get_logger().info("示教回放完成")
    except (OSError, RuntimeError, ValueError, TimeoutError, KeyboardInterrupt) as error:
        if node._motion_requested:
            for publisher in node._stop_pubs.values():
                publisher.publish(Bool(data=True))
        node.get_logger().error(f"示教回放失败: {error}")
    finally:
        for gripper in node._grippers.values():
            gripper.close(disable_torque=not node._post_sequence)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
