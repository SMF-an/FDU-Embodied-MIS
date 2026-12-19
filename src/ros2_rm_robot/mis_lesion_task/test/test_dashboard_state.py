#!/usr/bin/env python3
"""Unit tests for mis_lesion_task.status. No ROS, no hardware.

These cover the parts the dashboard and the executor must agree on: the
/lesion/status payload, the arm grading ladder, the start blockers, and the
cancel flag the run loop checks between instructions.

Run with:  /usr/bin/python3 test/test_dashboard_state.py
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from mis_lesion_task import geometry, plan, status  # noqa: E402


class FakeTarget:
    """Just the attribute status.calibration_blockers() reads."""

    def __init__(self, rcm_at_calibration):
        self.rcm_at_calibration = rcm_at_calibration


class ProgressTest(unittest.TestCase):
    def test_progress_is_a_fraction(self):
        self.assertAlmostEqual(status.progress_fraction(3, 12), 0.25)

    def test_an_empty_sequence_is_zero_not_a_division_error(self):
        self.assertEqual(status.progress_fraction(0, 0), 0.0)

    def test_progress_is_clamped(self):
        self.assertEqual(status.progress_fraction(99, 12), 1.0)
        self.assertEqual(status.progress_fraction(-1, 12), 0.0)


class CancellationTest(unittest.TestCase):
    def test_a_fresh_flag_is_clear(self):
        self.assertFalse(status.CancellationFlag())

    def test_requesting_a_cancel_latches(self):
        flag = status.CancellationFlag()
        flag.request()
        self.assertTrue(flag)
        flag.request()
        self.assertTrue(flag)

    def test_only_an_explicit_reset_clears_it(self):
        flag = status.CancellationFlag()
        flag.request()
        flag.reset()
        self.assertFalse(flag)


class CalibrationBlockerTest(unittest.TestCase):
    def setUp(self):
        self.config = plan.TaskConfig()
        self.tolerance = self.config.rcm_consistency_tolerance_m
        self.recorded = {
            "left": (0.30, 0.60, 0.18),
            "right": (0.30, 0.69, 0.18),
        }
        self.target = FakeTarget(dict(self.recorded))

    def test_a_missing_calibration_file_is_reported(self):
        problems = status.calibration_blockers(None, self.config, self.recorded)
        self.assertEqual(len(problems), 1)
        self.assertIn("标定", problems[0])

    def test_a_matching_rcm_point_passes(self):
        self.assertEqual(
            status.calibration_blockers(self.target, self.config, self.recorded), []
        )

    def test_a_drifted_rcm_point_is_rejected(self):
        moved = dict(self.recorded)
        moved["right"] = (self.recorded["right"][0], self.recorded["right"][1] + 0.01,
                          self.recorded["right"][2])
        problems = status.calibration_blockers(self.target, self.config, moved)
        self.assertEqual(len(problems), 1)
        self.assertIn("right", problems[0])
        self.assertIn("病灶点已失效", problems[0])

    def test_drift_just_inside_the_tolerance_is_accepted(self):
        moved = dict(self.recorded)
        right = self.recorded["right"]
        moved["right"] = (right[0], right[1] + self.tolerance * 0.5, right[2])
        self.assertEqual(
            status.calibration_blockers(self.target, self.config, moved), []
        )

    def test_a_missing_arm_is_reported_rather_than_treated_as_matching(self):
        problems = status.calibration_blockers(
            self.target, self.config, {"left": self.recorded["left"]}
        )
        self.assertEqual(len(problems), 1)
        self.assertIn("right", problems[0])

    def test_a_target_without_recorded_points_is_reported(self):
        problems = status.calibration_blockers(
            FakeTarget({}), self.config, self.recorded
        )
        self.assertEqual(len(problems), 1)
        self.assertIn("RCM", problems[0])


class StatusPayloadTest(unittest.TestCase):
    def test_the_payload_carries_the_fields_the_page_reads(self):
        payload = status.build_task_status(
            status.READY, step="left approach", step_index=1, total_steps=4,
            message="等待开始", blockers=["双臂未就绪"],
            grippers={"left": {"connected": True}}, target_loaded=True,
        )
        self.assertEqual(payload["state"], "READY")
        self.assertEqual(payload["step"], "left approach")
        self.assertAlmostEqual(payload["progress"], 0.25)
        self.assertEqual(payload["blockers"], ["双臂未就绪"])
        self.assertTrue(payload["grippers"]["left"]["connected"])
        self.assertTrue(payload["target_loaded"])

    def test_blockers_default_to_an_empty_list_not_none(self):
        payload = status.build_task_status(status.IDLE)
        self.assertEqual(payload["blockers"], [])
        self.assertEqual(payload["grippers"], {})
        self.assertEqual(payload["progress"], 0.0)


class RcmHealthTest(unittest.TestCase):
    """The ladder order matters: a milder condition must not mask a worse one."""

    def setUp(self):
        self.tolerance = 0.002
        self.healthy = {
            "pose_online": True,
            "frame_match": True,
            "geometry_error": "",
            "tip_radius_m": 0.20,
            "axis_error_m": 0.0005,
            "drift_m": 0.0,
            "tolerance_m": self.tolerance,
            "frame": "world",
        }

    def grade(self, **overrides):
        arguments = dict(self.healthy)
        arguments.update(overrides)
        return status.rcm_health(**arguments)

    def test_a_healthy_arm_is_ok(self):
        level, text = self.grade()
        self.assertEqual(level, status.LEVEL_OK)
        self.assertIn("world", text)

    def test_no_pose_is_offline(self):
        self.assertEqual(self.grade(pose_online=False)[0], status.LEVEL_OFFLINE)

    def test_a_frame_mismatch_is_its_own_level(self):
        self.assertEqual(self.grade(frame_match=False)[0], status.LEVEL_FRAME)

    def test_a_degenerate_quaternion_is_its_own_level(self):
        self.assertEqual(
            self.grade(geometry_error="invalid quaternion")[0],
            status.LEVEL_QUATERNION,
        )

    def test_a_radius_beyond_the_tool_is_out_of_range(self):
        self.assertEqual(
            self.grade(tip_radius_m=geometry.MAX_TOOL_RADIUS_M + 0.1)[0],
            status.LEVEL_RADIUS,
        )

    def test_a_tip_inside_the_initializing_radius_is_flagged(self):
        level, text = self.grade(tip_radius_m=geometry.INITIALIZING_RADIUS_M * 0.5)
        self.assertEqual(level, status.LEVEL_INITIALIZING)
        self.assertIn("倾转锁定", text)

    def test_an_axis_error_beyond_the_demo_tolerance_is_flagged(self):
        level, _ = self.grade(axis_error_m=geometry.RCM_TOLERANCE_M * 2.0)
        self.assertEqual(level, status.LEVEL_AXIS)

    def test_drift_beyond_the_calibration_tolerance_is_flagged(self):
        level, text = self.grade(drift_m=self.tolerance * 3.0)
        self.assertEqual(level, status.LEVEL_DRIFT)
        self.assertIn("病灶点已失效", text)

    def test_no_calibration_loaded_means_no_drift_rung(self):
        self.assertEqual(self.grade(drift_m=None)[0], status.LEVEL_OK)

    def test_an_offline_arm_does_not_report_drift(self):
        self.assertEqual(
            self.grade(pose_online=False, drift_m=self.tolerance * 3.0)[0],
            status.LEVEL_OFFLINE,
        )

    def test_initializing_outranks_an_axis_error(self):
        level, _ = self.grade(
            tip_radius_m=geometry.INITIALIZING_RADIUS_M * 0.5,
            axis_error_m=geometry.RCM_TOLERANCE_M * 2.0,
        )
        self.assertEqual(level, status.LEVEL_INITIALIZING)

    def test_an_axis_error_outranks_drift(self):
        level, _ = self.grade(
            axis_error_m=geometry.RCM_TOLERANCE_M * 2.0, drift_m=self.tolerance * 3.0
        )
        self.assertEqual(level, status.LEVEL_AXIS)


if __name__ == "__main__":
    unittest.main(verbosity=2)
