"""Offline sequence, feedback, failure, and gripper cleanup tests."""

import copy
import math
from pathlib import Path
import sys
import threading
import time
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import test_relative_playback as fixtures
from rm_rcm_web_teleop.dual_server import ServoController
from rm_rcm_web_teleop.post_replay import axial_target, pose_errors, pose_reached, sequence_steps
from rm_rcm_web_teleop.teaching_playback import RcmTeachingPlayback


class PostReplayTests(unittest.TestCase):
    def setUp(self):
        self.fixture = fixtures.RelativePlaybackTests()
        self.fixture.setUp()
        self.node = self.fixture.node()
        self.node._post_sequence = True
        self.node._rcm_snapshot = copy.deepcopy(self.node._rcms)
        self.node._end_targets = copy.deepcopy(self.node._poses)
        self.anchors = copy.deepcopy(self.node._poses)

    def test_exact_sequence_and_return_positions(self):
        steps = sequence_steps(self.anchors, self.node._rcms)
        self.assertEqual([(side, action) for side, action, _ in steps], [
            ("left", "open"), ("left", "move"), ("left", "close"),
            ("right", "open"), ("right", "move"), ("right", "close"),
            ("right", "open"), ("right", "move"), ("right", "close"),
            ("right", "open"), ("right", "move"), ("right", "close"),
            ("left", "move"), ("right", "move"), ("right", "move"), ("right", "move"),
        ])
        offsets = {side: [] for side in self.node.SIDES}
        for side, action, target in steps:
            if action == "move":
                self.assertEqual(target["orientation"], self.anchors[side]["orientation"])
                offsets[side].append(round(target["position"]["z"] - self.anchors[side]["position"]["z"], 6))
        self.assertEqual(offsets, {"left": [0.005, 0.0], "right": [0.005, 0.010, 0.015, 0.010, 0.005, 0.0]})
        self.assertEqual(steps[-1][2], self.anchors["right"])
        self.assertEqual(steps[-4][2], self.anchors["left"])

    def test_uses_tool_axis_not_world_z(self):
        anchor = fixtures.pose((0.05, 0, 0))
        anchor["orientation"] = dict(x=0, y=math.sqrt(0.5), z=0, w=math.sqrt(0.5))
        target = axial_target(anchor, fixtures.point((0, 0, 0)), 0.005)
        self.assertAlmostEqual(target["position"]["x"], 0.055)
        self.assertAlmostEqual(target["position"]["z"], 0.0)

    def test_pose_confirmation_checks_orientation_and_frame(self):
        target = fixtures.pose((0, 0, 0.05))
        actual = copy.deepcopy(target)
        actual["orientation"]["w"] = -1
        self.assertTrue(pose_reached(actual, target))
        actual["position"]["z"] += 0.002
        self.assertFalse(pose_reached(actual, target))
        actual = copy.deepcopy(target)
        actual["orientation"] = dict(x=0, y=0, z=1, w=0)
        self.assertFalse(pose_reached(actual, target))
        actual = copy.deepcopy(target)
        actual["frame_id"] = "other"
        self.assertFalse(pose_reached(actual, target))

    def test_diagnostics_distinguish_position_and_orientation_errors(self):
        target = fixtures.pose((0, 0, 0.05))
        actual = copy.deepcopy(target)
        actual["position"]["x"] = 0.002
        actual["orientation"] = dict(x=0, y=0, z=math.sin(math.radians(1)), w=math.cos(math.radians(1)))
        position_error, angle_error = pose_errors(actual, target)
        self.assertAlmostEqual(position_error, 0.002)
        self.assertAlmostEqual(angle_error, 2.0)
        self.node._poses["left"] = actual
        details = self.node.target_diagnostics("left", target)
        self.assertIn("位置误差=2.000 mm", details)
        self.assertIn("姿态误差=2.000 度", details)
        self.assertIn("busy=False", details)
        self.assertIn("目标位置", details)

    def configure_execution(self):
        events = []
        self.node.confirm_target = Mock(side_effect=lambda side, target: copy.deepcopy(self.node._poses[side]))
        self.node.command_gripper = Mock(side_effect=lambda side, action: events.append((side, action)))

        def move(side, message):
            events.append((side, "move"))
            self.node._poses[side] = {
                "frame_id": message.header.frame_id,
                "position": {key: getattr(message.pose.position, key) for key in "xyz"},
                "orientation": {key: getattr(message.pose.orientation, key) for key in "xyzw"},
            }
            self.node._pose_received[side] = time.monotonic()

        for side in self.node.SIDES:
            self.node._pubs[side].publish.side_effect = lambda message, arm=side: move(arm, message)
        return events

    def test_runner_keeps_closed_and_returns_to_measured_anchors(self):
        events = self.configure_execution()
        self.node.run_post_sequence()
        self.assertEqual(events, [(side, action) for side, action, _ in sequence_steps(self.anchors, self.node._rcms)])
        self.assertEqual(self.node._poses, self.anchors)
        self.assertEqual(self.node.wait_for_motion.call_count, 8)
        self.assertEqual(self.node.confirm_target.call_count, 8)

    def test_replay_continues_into_sequence_after_final_confirmation(self):
        events = self.configure_execution()
        self.node.replay(self.fixture.actions)
        self.assertEqual(events[:3], [("left", "move"), ("right", "close"), ("right", "move")])
        self.assertEqual(len(events), 19)
        self.assertAlmostEqual(self.node._poses["left"]["position"]["z"], 0.4)
        self.assertAlmostEqual(self.node._poses["right"]["position"]["z"], 0.2)
        self.assertEqual(self.node.confirm_target.call_count, 10)

    def test_replay_target_failure_does_not_start_sequence(self):
        events = self.configure_execution()
        self.node.confirm_target.side_effect = TimeoutError("partial motion")
        self.node.run_post_sequence = Mock()
        self.node.replay(self.fixture.actions)
        self.assertGreater(len(events), 1)
        self.node.run_post_sequence.assert_called_once()

    def test_gripper_wait_requires_feedback_not_just_command_success(self):
        self.node.get_parameter = Mock(return_value=type("Parameter", (), {"value": 0.01})())
        self.node._grippers["left"].grip_reached.side_effect = [False, True]
        self.node.command_gripper("left", "close")
        self.assertEqual(self.node._grippers["left"].grip_reached.call_count, 2)
        self.node._grippers["left"].grip_reached.side_effect = None
        self.node._grippers["left"].grip_reached.return_value = False
        self.assertFalse(self.node.command_gripper("left", "close"))

    def test_end_pose_failure_prevents_gripper_actions(self):
        self.configure_execution()
        self.node.confirm_target.side_effect = TimeoutError("not reached")
        self.node.run_post_sequence()
        self.assertGreater(self.node.command_gripper.call_count, 0)

    def test_move_failure_prevents_close_and_remaining_actions(self):
        events = self.configure_execution()
        self.node.wait_for_motion.side_effect = RuntimeError("rejected")
        self.node.run_post_sequence()
        self.assertGreater(len(events), 2)

    def test_gripper_failure_prevents_insertion(self):
        self.configure_execution()
        self.node.command_gripper.side_effect = RuntimeError("gripper failed")
        self.node.run_post_sequence()
        self.assertGreater(sum(publisher.publish.call_count for publisher in self.node._pubs.values()), 0)

    def test_sequence_does_not_preflight_gripper_connection(self):
        self.node._grippers["left"].connected = False
        self.node._grippers["right"].connected = False
        with patch("rm_rcm_web_teleop.teaching_playback.sequence_steps", return_value=[]):
            self.node.prepare_post_sequence(self.fixture.actions)
        self.assertEqual(set(self.node._end_targets), set(self.node.SIDES))

    def test_confirm_target_needs_new_feedback(self):
        target = self.node._end_targets["left"]
        self.node.spin_checked.side_effect = lambda: self.node._pose_received.update(left=time.monotonic())
        actual = self.node.confirm_target("left", target)
        self.assertEqual(actual, target)
        self.node.spin_checked.side_effect = None
        self.node.get_parameter = Mock(return_value=type("Parameter", (), {"value": 0.001})())
        with self.assertRaises(TimeoutError):
            self.node.confirm_target("left", target)

    def test_stop_request_aborts(self):
        self.node._stop_requested = True
        with patch("rm_rcm_web_teleop.teaching_playback.rclpy.spin_once"):
            with self.assertRaisesRegex(RuntimeError, "停止请求"):
                RcmTeachingPlayback.spin_checked(self.node)

    def test_absolute_replay_supports_sequence_without_recorded_rcm(self):
        self.node._relative = False
        self.node._rcms = copy.deepcopy(self.fixture.recorded)
        self.node._recorded_rcms = None
        self.node._poses = copy.deepcopy(self.fixture.starts)
        self.node.prepare_axial = Mock()
        events = self.configure_execution()
        self.node.replay(self.fixture.actions)
        self.assertEqual(len(events), 19)
        self.assertEqual(self.node.wait_for_start_result.call_count, 2)
        for publisher in self.node._start_pubs.values():
            publisher.publish.assert_called_once()
        self.node.prepare_axial.assert_not_called()
        self.assertAlmostEqual(self.node._poses["left"]["position"]["z"], 0.1)
        self.assertAlmostEqual(self.node._poses["right"]["position"]["z"], 0.2)
        self.assertAlmostEqual(self.node._poses["right"]["position"]["x"], 1.0)
        self.assertEqual(self.node._rcm_snapshot, self.fixture.recorded)

    def test_absolute_invalid_ending_rcm_fails_before_start_recovery(self):
        self.node._relative = False
        self.node._rcms = copy.deepcopy(self.fixture.recorded)
        self.fixture.actions[-1]["position"]["x"] += 0.01
        with self.assertRaisesRegex(ValueError, "满足 RCM"):
            self.node.replay(self.fixture.actions)
        for publisher in (*self.node._start_pubs.values(), *self.node._pubs.values()):
            publisher.publish.assert_not_called()

    def servo(self):
        servo = object.__new__(ServoController)
        servo.connected = True
        servo.port_open = True
        servo.port = Mock()
        servo.servo = Mock()
        servo.lock = threading.Lock()
        servo.settings = dict(servo_id=1, min_position=20, max_position=1003, close_position=850, open_position=762)
        return servo

    def test_gripper_feedback_rejects_moving_or_failed_reads(self):
        servo = self.servo()
        servo.servo.ReadPos.return_value = (850, 0, 0)
        servo.servo.ReadMoving.return_value = (0, 0, 0)
        self.assertTrue(servo.grip_reached("close"))
        self.assertFalse(servo.grip_reached("open"))
        servo.servo.ReadMoving.return_value = (1, 0, 0)
        self.assertFalse(servo.grip_reached("close"))
        servo.servo.ReadPos.return_value = (850, -1, 0)
        with self.assertRaises(RuntimeError):
            servo.grip_reached("close")

    def test_cleanup_preserves_torque_only_when_requested(self):
        servo = self.servo()
        servo.close(disable_torque=False)
        servo.servo.write1ByteTxRx.assert_not_called()
        servo.port.closePort.assert_called_once()
        servo = self.servo()
        servo.close()
        servo.servo.write1ByteTxRx.assert_called_once_with(1, ServoController.TORQUE_ENABLE, 0)


if __name__ == "__main__":
    unittest.main()
