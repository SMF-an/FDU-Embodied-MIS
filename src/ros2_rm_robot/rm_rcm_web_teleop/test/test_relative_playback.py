"""Offline relative replay tests; no ROS graph, serial ports, or robot commands."""

import copy
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from builtin_interfaces.msg import Time
from geometry_msgs.msg import PointStamped, PoseStamped
from sensor_msgs.msg import JointState

from rm_rcm_web_teleop.relative_playback import (
    axial_preparation_target, pose_geometry, translate_teaching, trim_initial_motion,
)
from rm_rcm_web_teleop.dual_server import DualRcmWebTeleop
from rm_rcm_web_teleop.teaching_playback import RcmTeachingPlayback


def point(position, frame="base_link"):
    return {"frame_id": frame, "position": dict(zip("xyz", position))}


def pose(position):
    return {**point(position), "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}}


class RelativePlaybackTests(unittest.TestCase):
    def setUp(self):
        self.recorded = {"left": point((0, 0, 0)), "right": point((1, 0, 0))}
        self.current = {"left": point((0.1, 0.2, 0.3)), "right": point((0.8, -0.1, 0))}
        self.starts = {"left": pose((0, 0, 0.05)), "right": pose((1, 0, 0.07))}
        self.actions = [
            {**pose((0, 0, 0.1)), "arm": "left", "time_sec": 0.0},
            {"type": "gripper", "arm": "right", "action": "close", "time_sec": 0.0},
            {**pose((1, 0, 0.2)), "arm": "right", "time_sec": 0.0},
        ]

    def translate(self):
        return translate_teaching(self.starts, self.actions, self.recorded, self.current)

    def test_independent_offsets_preserve_geometry_and_actions(self):
        original = copy.deepcopy((self.starts, self.actions, self.recorded, self.current))
        starts, actions = self.translate()
        self.assertEqual(starts["left"]["position"], dict(x=0.1, y=0.2, z=0.35))
        self.assertEqual(starts["right"]["position"], dict(x=0.8, y=-0.1, z=0.07))
        for source, target in zip(self.actions, actions):
            if source.get("type") == "gripper":
                self.assertEqual(source, target)
                continue
            side = source["arm"]
            for axis in "xyz":
                self.assertAlmostEqual(
                    source["position"][axis] - self.recorded[side]["position"][axis],
                    target["position"][axis] - self.current[side]["position"][axis],
                )
            self.assertEqual(source["orientation"], target["orientation"])
            self.assertEqual(source["time_sec"], target["time_sec"])
        self.assertEqual(original, (self.starts, self.actions, self.recorded, self.current))

    def test_zero_offset_is_identity(self):
        starts, actions = translate_teaching(self.starts, self.actions, self.recorded, self.recorded)
        self.assertEqual(starts, self.starts)
        self.assertEqual(actions, self.actions)

    def test_recording_marks_changed_rcm_even_if_restored(self):
        node = object.__new__(DualRcmWebTeleop)
        node._lock = threading.Lock()
        node._teach_lock = threading.Lock()
        node._rcms = {}
        node._rcm_received = {}
        node._session = {
            "state": "recording", "rcm_points": self.recorded,
            "rcm_points_stable": True,
        }
        message = PointStamped()
        message.header.frame_id = "base_link"
        node._on_rcm("left", message)
        self.assertTrue(node._session["rcm_points_stable"])
        message.point.x = 0.01
        node._on_rcm("left", message)
        message.point.x = 0.0
        node._on_rcm("left", message)
        self.assertFalse(node._session["rcm_points_stable"])

    def test_reject_missing_rcm_and_frames(self):
        for invalid in (None, {}, {"left": self.recorded["left"]}):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                translate_teaching(self.starts, self.actions, invalid, self.current)
        self.current["right"]["frame_id"] = "other_base"
        with self.assertRaisesRegex(ValueError, "frames must match"):
            self.translate()

    def test_validate_every_target_before_motion(self):
        for invalid in (float("nan"), float("inf")):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                self.actions[-1]["position"]["x"] = invalid
                self.translate()
        self.actions[-1]["position"]["x"] = 1.0
        self.actions[-1]["orientation"]["w"] = 0.0
        with self.assertRaisesRegex(ValueError, "unit quaternion"):
            self.translate()

    def node(self, relative=True):
        node = object.__new__(RcmTeachingPlayback)
        params = {
            "speed": 1.0, "pause_limit_sec": 10.0, "rcm_timeout_sec": 0.1,
            "busy_timeout_sec": 0.1, "motion_start_timeout_sec": 0.0,
            "start_pose_timeout_sec": 1.0,
            "rcm_stale_timeout_sec": 3.0,
        }
        node.get_parameter = Mock(side_effect=lambda name: SimpleNamespace(value=params[name]))
        node.get_logger = Mock(return_value=Mock())
        node.get_clock = Mock(return_value=Mock(now=Mock(return_value=Mock(
            to_msg=Mock(return_value=Time(sec=1))
        ))))
        node._relative = relative
        node._post_sequence = False
        node._stop_requested = False
        node._pending_motion = {}
        node._motion_results = {}
        node._last_motion_id = 0
        node._result_subs = dict.fromkeys(node.SIDES, object())
        node.count_publishers = Mock(return_value=1)
        node._rcms = copy.deepcopy(self.current)
        node._recorded_rcms = self.recorded
        node._rcm_received = {side: time.monotonic() for side in node.SIDES}
        node._rcm_snapshot = None
        node._poses = self.translate()[0]
        node._pose_received = {side: time.monotonic() for side in node.SIDES}
        node._busy_received = set(node.SIDES)
        node._busy = dict.fromkeys(node.SIDES, False)
        node._start_poses = self.starts
        node._start_joints = {side: {"names": ["joint1"], "positions": [0.3]} for side in node.SIDES}
        node._start_results = dict.fromkeys(node.SIDES)
        node._start_pubs = {side: Mock(get_subscription_count=Mock(return_value=1)) for side in node.SIDES}
        node._pubs = {side: Mock(get_subscription_count=Mock(return_value=1)) for side in node.SIDES}
        node._grippers = {side: Mock(set_grip=Mock(return_value=(True, "ok"))) for side in node.SIDES}
        node.spin_checked = Mock()
        node.wait_for_start_result = Mock()
        node.wait_for_motion = Mock()
        return node

    def test_relative_replay_skips_start_recovery(self):
        node = self.node()
        for publisher in node._start_pubs.values():
            publisher.get_subscription_count.return_value = 0
        node.replay(self.actions)
        for side in node.SIDES:
            node._start_pubs[side].publish.assert_not_called()
            node._pubs[side].publish.assert_called_once()
        node.wait_for_start_result.assert_not_called()
        target = node._pubs["left"].publish.call_args.args[0]
        self.assertIsInstance(target, PoseStamped)
        self.assertAlmostEqual(target.pose.position.z, 0.4)
        node._grippers["right"].set_grip.assert_called_once_with("close")

    def test_relative_replay_needs_no_start_publishers(self):
        node = self.node()
        node._start_pubs = {}
        node.replay(self.actions)
        node.wait_for_start_result.assert_not_called()
        self.assertEqual(node.wait_for_motion.call_count, 2)

    def test_trim_only_leading_shallow_motion_preserves_grippers(self):
        actions = [
            {**pose((0, 0, 0.01)), "arm": "left", "time_sec": 1},
            {"type": "gripper", "arm": "left", "action": "open", "time_sec": 2},
            {**pose((1, 0, 0.02)), "arm": "right", "time_sec": 3},
            {**pose((0, 0, 0.022)), "arm": "left", "time_sec": 4},
            {**pose((0, 0, 0.01)), "arm": "left", "time_sec": 5},
            {**pose((1, 0, 0.024)), "arm": "right", "time_sec": 6},
        ]
        retained, skipped, sides = trim_initial_motion(actions, self.recorded)
        self.assertEqual([action["time_sec"] for action in retained], [2, 4, 5, 6])
        self.assertEqual(skipped, {"left": 1, "right": 1})
        self.assertEqual(sides, {"left", "right"})

    def test_no_eligible_target_fails_before_preparation(self):
        node = self.node()
        self.actions[0]["position"]["z"] = 0.01
        node.prepare_axial = Mock()
        with self.assertRaisesRegex(ValueError, "没有超过 20 mm"):
            node.replay(self.actions)
        node.prepare_axial.assert_not_called()
        for publisher in node._pubs.values():
            publisher.publish.assert_not_called()

    def test_axial_steps_hold_orientation_and_stop_above_threshold(self):
        pivot = point((0, 0, 0))
        current = pose((0, 0, 0))
        depths = []
        while True:
            target = axial_preparation_target(current, pivot)
            if target is None:
                break
            self.assertEqual(target["orientation"], current["orientation"])
            self.assertLessEqual(target["position"]["z"] - current["position"]["z"], 0.005000001)
            current = target
            depths.append(current["position"]["z"])
        self.assertEqual(len(depths), 5)
        self.assertAlmostEqual(depths[-1], 0.021)
        with self.assertRaises(ValueError):
            axial_preparation_target(pose((0.003, 0, 0)), pivot)
        with self.assertRaises(ValueError):
            axial_preparation_target(pose((0, 0, -0.01)), pivot)

    def test_preparation_uses_actual_pose_feedback(self):
        node = self.node()
        node._rcm_snapshot = node._rcms
        node._poses["left"] = {**pose((0.1, 0.2, 0.3))}
        observed_depths = []

        def feedback():
            publisher = node._pubs["left"].publish
            if publisher.call_args:
                target = publisher.call_args.args[0]
                current = node._poses["left"]
                current["position"] = {key: getattr(target.pose.position, key) for key in "xyz"}
                observed_depths.append(pose_geometry(current, node._rcms["left"])[1])
            node._pose_received["left"] = time.monotonic()

        node.spin_checked.side_effect = feedback
        node.prepare_axial("left")
        self.assertGreater(observed_depths[-1], 0.020)
        self.assertGreaterEqual(node._pubs["left"].publish.call_count, 4)

    def test_preparation_stops_on_no_progress(self):
        node = self.node()
        node._rcm_snapshot = node._rcms
        node._poses["left"] = pose((0.1, 0.2, 0.3))
        node.spin_checked.side_effect = lambda: node._pose_received.update(left=time.monotonic())
        with self.assertRaisesRegex(RuntimeError, "没有实际插入进展"):
            node.prepare_axial("left")
        node._pubs["left"].publish.assert_called_once()

    def test_preparation_waits_past_initial_unchanged_feedback(self):
        node = self.node()
        node._rcm_snapshot = node._rcms
        node._poses["left"] = pose((0.1, 0.2, 0.32045))
        feedback_count = 0

        def feedback():
            nonlocal feedback_count
            node._pose_received["left"] = time.monotonic()
            if node._pubs["left"].publish.called:
                feedback_count += 1
                if feedback_count >= 3:
                    node._poses["left"]["position"]["z"] = 0.32051

        node.spin_checked.side_effect = feedback
        node.prepare_axial("left")
        self.assertEqual(feedback_count, 3)
        node._pubs["left"].publish.assert_called_once()

    def test_preparation_missing_new_feedback_times_out_without_retry(self):
        node = self.node()
        node._rcm_snapshot = node._rcms
        node._poses["left"] = pose((0.1, 0.2, 0.3))
        with self.assertRaisesRegex(TimeoutError, "未收到新的空闲位姿"):
            node.prepare_axial("left")
        node._pubs["left"].publish.assert_called_once()

    def test_preparation_rejects_stale_pose(self):
        node = self.node()
        node._rcm_snapshot = node._rcms
        node._pose_received["left"] -= 2
        with self.assertRaisesRegex(RuntimeError, "过期"):
            node.prepare_axial("left")
        node._pubs["left"].publish.assert_not_called()

    def test_absolute_replay_preserves_joint_start(self):
        node = self.node(relative=False)
        node.replay(self.actions)
        for side in node.SIDES:
            target = node._start_pubs[side].publish.call_args.args[0]
            self.assertIsInstance(target, JointState)
            self.assertEqual(list(target.position), [0.3])
        target = node._pubs["left"].publish.call_args.args[0]
        self.assertEqual(target.pose.position.z, 0.1)

    def test_invalid_last_target_sends_no_motion(self):
        node = self.node()
        self.actions[-1]["frame_id"] = "wrong_frame"
        with self.assertRaises(ValueError):
            node.replay(self.actions)
        for publisher in (*node._pubs.values(), *node._start_pubs.values()):
            publisher.publish.assert_not_called()

    def test_changed_or_stale_rcm_aborts(self):
        node = self.node()
        node._rcm_snapshot = copy.deepcopy(node._rcms)
        with patch("rm_rcm_web_teleop.teaching_playback.rclpy.spin_once"), patch(
            "rm_rcm_web_teleop.teaching_playback.rclpy.ok", return_value=True
        ):
            node._rcms["left"]["position"]["x"] += 0.01
            with self.assertRaisesRegex(RuntimeError, "changed"):
                RcmTeachingPlayback.spin_checked(node)
            node._rcms = copy.deepcopy(node._rcm_snapshot)
            node._rcm_received["right"] -= 4.0
            with self.assertRaisesRegex(RuntimeError, "stale"):
                RcmTeachingPlayback.spin_checked(node)

    def test_unacknowledged_relative_target_fails(self):
        node = self.node()
        with patch("rm_rcm_web_teleop.teaching_playback.rclpy.ok", return_value=True):
            self.assertFalse(RcmTeachingPlayback.wait_for_motion(node, "left"))

    def test_result_matching_and_failure_are_independent_of_busy(self):
        node = self.node()
        node._pending_motion["left"] = 123
        node._on_motion_result("left", SimpleNamespace(data="122|succeeded|old"))
        self.assertNotIn("left", node._motion_results)
        node._on_motion_result("left", SimpleNamespace(data="123|planning_failed|fraction=0.5"))
        node._on_motion_result("left", SimpleNamespace(data="123|accepted|late"))
        with patch("rm_rcm_web_teleop.teaching_playback.rclpy.ok", return_value=True):
            self.assertFalse(RcmTeachingPlayback.wait_for_motion(node, "left"))

    def test_success_without_busy_transition_is_accepted(self):
        node = self.node()
        node._pending_motion["left"] = 123
        node._on_motion_result("left", SimpleNamespace(data="123|succeeded|done"))
        with patch("rm_rcm_web_teleop.teaching_playback.rclpy.ok", return_value=True):
            RcmTeachingPlayback.wait_for_motion(node, "left")

    def test_motion_ids_are_unique_and_clear_previous_result(self):
        node = self.node()
        node.send_motion("left", self.actions[0])
        first = node._pending_motion["left"]
        node._motion_results["left"] = ("succeeded", "old")
        node.send_motion("left", self.actions[0])
        self.assertGreater(node._pending_motion["left"], first)
        self.assertNotIn("left", node._motion_results)
        node._last_motion_id = (1 << 32) | 999_999_999
        node.send_motion("left", self.actions[0])
        stamp = node._pubs["left"].publish.call_args.args[0].header.stamp
        self.assertEqual((stamp.sec, stamp.nanosec), (2, 0))

    def test_old_controller_is_rejected_without_sending_target(self):
        node = self.node()
        node.count_publishers.return_value = 0
        with self.assertRaisesRegex(TimeoutError, "重启 rm65_rcm_demo"):
            node.send_motion("left", self.actions[0])
        node._pubs["left"].publish.assert_not_called()

    def test_discovery_uses_node_graph_api_for_both_arms(self):
        node = self.node()
        node.wait_for_controller_state()
        topics = {call.args[0] for call in node.count_publishers.call_args_list}
        self.assertEqual(topics, {
            "/left_arm/rcm_demo/playback_result",
            "/right_arm/rcm_demo/playback_result",
        })
        node.count_publishers.reset_mock()
        node.send_motion("right", self.actions[-1])
        node.count_publishers.assert_called_once_with("/right_arm/rcm_demo/playback_result")

    def test_busy_idle_alone_does_not_complete_motion(self):
        node = self.node()
        node._pending_motion["left"] = 123
        node._motion_results["left"] = ("accepted", "planning")
        with patch("rm_rcm_web_teleop.teaching_playback.rclpy.ok", return_value=True):
            self.assertFalse(RcmTeachingPlayback.wait_for_motion(node, "left"))

    def test_old_recording_absolute_only_and_unstable_rcm_rejected(self):
        node = self.node()
        document = {
            "format": "rm_rcm_teaching_v2", "start_poses": self.starts,
            "start_joints": node._start_joints, "actions": self.actions,
        }
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trajectory.json"
            node.get_parameter = Mock(return_value=SimpleNamespace(value=str(path)))
            path.write_text(json.dumps(document))
            with self.assertRaises(ValueError):
                node.load_actions()
            node._relative = False
            self.assertEqual(node.load_actions()[1], self.actions)
            node._relative = True
            document.update(rcm_points=self.recorded, rcm_points_stable=False)
            path.write_text(json.dumps(document))
            with self.assertRaises(ValueError):
                node.load_actions()
            document["rcm_points_stable"] = True
            path.write_text(json.dumps(document))
            self.assertEqual(node.load_actions()[1], self.actions)


if __name__ == "__main__":
    unittest.main()
