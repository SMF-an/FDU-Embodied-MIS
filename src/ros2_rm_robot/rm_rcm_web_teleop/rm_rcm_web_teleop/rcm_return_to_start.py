#!/usr/bin/env python3
"""Restore recorded RCM teaching start joints without Cartesian IK."""

import json
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import UInt64


class RcmReturnToStart(Node):
    SIDES = ("left", "right")

    def __init__(self):
        super().__init__("rcm_return_to_start")
        self.declare_parameter("file", "")
        self.declare_parameter("arm", "both")
        self.declare_parameter("timeout_sec", 120.0)
        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._joint_publishers = {
            side: self.create_publisher(
                JointState, f"/{side}_arm/rcm_demo/playback_start_joints", 10
            )
            for side in self.SIDES
        }
        self._results = {side: None for side in self.SIDES}
        self._result_subscriptions = [
            self.create_subscription(
                UInt64,
                f"/{side}_arm/rcm_demo/playback_start_result",
                lambda message, arm=side: self._results.__setitem__(arm, message.data),
                qos,
            )
            for side in self.SIDES
        ]

    def load_joints(self):
        raw_path = self.get_parameter("file").value
        if not raw_path:
            raise ValueError("parameter file is required")
        path = os.path.abspath(os.path.expanduser(raw_path))
        with open(path, "r", encoding="utf-8") as stream:
            document = json.load(stream)
        joints = document.get("start_joints")
        if not isinstance(joints, dict):
            raise ValueError("file contains no start_joints")
        selected = self.get_parameter("arm").value
        if selected == "both":
            sides = self.SIDES
        elif selected in self.SIDES:
            sides = (selected,)
        else:
            raise ValueError("arm must be left, right, or both")
        result = {}
        for side in sides:
            entry = joints.get(side)
            if (not isinstance(entry, dict) or not isinstance(entry.get("names"), list)
                    or not isinstance(entry.get("positions"), list)
                    or len(entry["names"]) != len(entry["positions"])
                    or not entry["positions"]):
                raise ValueError(f"invalid start_joints for {side} arm")
            result[side] = entry
        return path, result

    def restore(self, joints):
        timeout = float(self.get_parameter("timeout_sec").value)
        if timeout <= 0.0:
            raise ValueError("timeout_sec must be greater than zero")
        for side, entry in joints.items():
            message = JointState()
            message.header.stamp = self.get_clock().now().to_msg()
            message.name = [str(name) for name in entry["names"]]
            message.position = [float(value) for value in entry["positions"]]
            request_id = (int(message.header.stamp.sec) << 32) | int(message.header.stamp.nanosec)
            self._results[side] = None
            deadline = time.monotonic() + timeout
            while rclpy.ok() and time.monotonic() < deadline:
                self._joint_publishers[side].publish(message)
                rclpy.spin_once(self, timeout_sec=0.05)
                result = self._results[side]
                if result == request_id:
                    self.get_logger().info(f"{side} 臂已回到记录的 RCM 起始关节位姿")
                    break
                if result == (request_id | (1 << 63)):
                    raise RuntimeError(f"{side} 臂 MoveIt 关节位姿恢复失败")
                time.sleep(0.2)
            else:
                raise TimeoutError(f"{side} 臂等待关节位姿恢复超时")


def main(args=None):
    rclpy.init(args=args)
    node = RcmReturnToStart()
    try:
        path, joints = node.load_joints()
        node.get_logger().warn(f"将从 {path} 恢复 {', '.join(joints)} 臂的记录关节位姿")
        node.restore(joints)
    except (OSError, ValueError, RuntimeError, TimeoutError) as error:
        node.get_logger().error(f"恢复失败: {error}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
