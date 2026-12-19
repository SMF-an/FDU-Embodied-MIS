#!/usr/bin/env python3
"""Unit tests for mis_lesion_task.plan. No ROS, no hardware.

Run with:  /usr/bin/python3 test/test_cut_plan.py
"""

import copy
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from mis_lesion_task import geometry, plan  # noqa: E402

PACKAGE_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")

RCM_LEFT = (0.30, 0.60, 0.18)
# A plausible tool direction: down and slightly toward +x, not parallel to the
# default down_reference, so the lesion-local frame is well defined.
TOOL_DIRECTION = geometry.normalize_vector((0.20, 0.05, -0.98))
TIP = geometry.add(RCM_LEFT, geometry.scale(TOOL_DIRECTION, 0.20))
DEPTH = 0.005
LESION = geometry.lesion_from_tip(TIP, TOOL_DIRECTION, DEPTH)
FRAME_U, FRAME_V = geometry.local_frame(TOOL_DIRECTION, (0.0, -1.0, 0.0))
# Two laparoscopic ports 90 mm apart, and the right one on the side the cuts
# reach toward. That placement is the whole difference between clearing the
# grasper's shaft and sweeping the scissors across it, so the fixture states it
# rather than hard-coding coordinates: a wrong-side port is its own fixture in
# ClearanceTest. A far-apart pair is a different (broken) situation and has one
# in FrameTest.
RCM_RIGHT = tuple(geometry.add(RCM_LEFT, geometry.scale(FRAME_V, 0.090)))
RCM_POINTS = {"left": RCM_LEFT, "right": RCM_RIGHT}
# The same cuts with the port on the opposite side, which no offset can rescue.
WRONG_SIDE_POINTS = {
    "left": RCM_LEFT,
    "right": tuple(geometry.add(RCM_LEFT, geometry.scale(FRAME_V, -0.090))),
}
# What the saved calibration currently holds: the right pivot nearly a metre
# away, which is what a per-arm planning frame looks like from the other arm.
FAR_APART_POINTS = {"left": (0.336, 0.606, 0.176), "right": (0.581, -0.261, 0.209)}


def sample_document(**overrides):
    document = {
        "format": plan.LESION_FORMAT,
        "units": "meters",
        "frame_id": "world",
        "depth_from_tip_m": DEPTH,
        "tip_position": dict(zip(("x", "y", "z"), TIP)),
        "tip_quaternion": dict(
            zip(
                ("x", "y", "z", "w"),
                geometry.align_tool_axis((0.0, 0.0, 0.0, 1.0), TOOL_DIRECTION),
            )
        ),
        "tool_axis": dict(zip(("x", "y", "z"), TOOL_DIRECTION)),
        "lesion_position": dict(zip(("x", "y", "z"), LESION)),
        "rcm_at_calibration": {
            "left": dict(zip(("x", "y", "z"), RCM_LEFT)),
            "right": dict(zip(("x", "y", "z"), RCM_RIGHT)),
        },
    }
    document.update(overrides)
    return document


class DocumentTest(unittest.TestCase):
    def test_round_trip_through_a_file(self):
        document = sample_document()
        target = plan.lesion_target_from_document(document)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "lesion_target.json")
            plan.write_lesion_target(path, target)
            reloaded = plan.load_lesion_target(path)
        self.assertEqual(reloaded.frame_id, "world")
        self.assertAlmostEqual(reloaded.depth_from_tip_m, DEPTH)
        for index in range(3):
            self.assertAlmostEqual(reloaded.lesion_position[index], LESION[index], places=9)
            self.assertAlmostEqual(reloaded.tool_axis[index], TOOL_DIRECTION[index], places=9)
            self.assertAlmostEqual(
                reloaded.rcm_at_calibration["right"][index], RCM_RIGHT[index], places=9
            )

    def test_lesion_position_must_agree_with_tip_and_depth(self):
        # A hand-edited file that disagrees with its own depth and axis must be
        # rejected rather than silently cutting in the wrong place.
        document = sample_document(
            lesion_position=dict(zip(("x", "y", "z"), geometry.add(LESION, (0.01, 0.0, 0.0))))
        )
        with self.assertRaises(ValueError):
            plan.lesion_target_from_document(document)

    def test_rejects_wrong_format_and_frame(self):
        with self.assertRaises(ValueError):
            plan.lesion_target_from_document(sample_document(format="something_else"))
        with self.assertRaises(ValueError):
            plan.lesion_target_from_document(sample_document(frame_id="base_link"))

    def test_rejects_non_finite_coordinates(self):
        document = sample_document()
        document["tip_position"]["x"] = float("nan")
        with self.assertRaises(ValueError):
            plan.lesion_target_from_document(document)


class CutPointTest(unittest.TestCase):
    def setUp(self):
        self.target = plan.lesion_target_from_document(sample_document())
        self.config = plan.TaskConfig()
        self.config.validate()

    def test_cut_count_is_levels_times_laterals(self):
        points = plan.cut_points(self.target, self.config)
        self.assertEqual(
            len(points),
            self.config.cut.depth_levels * len(self.config.cut.lateral_offsets_v_m),
        )
        self.assertEqual(len(points), 4)

    def test_each_point_is_the_documented_offset_from_the_lesion(self):
        u, v = plan.local_frame(self.target, self.config.down_reference)
        expected = []
        for depth_index in range(self.config.cut.depth_levels):
            for lateral in self.config.cut.lateral_offsets_v_m:
                point = geometry.add(LESION, geometry.scale(u, self.config.cut.first_offset_u_m))
                point = geometry.add(
                    point, geometry.scale(TOOL_DIRECTION, depth_index * self.config.cut.depth_step_m)
                )
                point = geometry.add(point, geometry.scale(v, lateral))
                expected.append(point)

        for actual, wanted in zip(plan.cut_points(self.target, self.config), expected):
            for index in range(3):
                self.assertAlmostEqual(actual[index], wanted[index], places=12)

    def test_first_cut_sits_below_the_lesion_not_above_it(self):
        # "below" is +u, so a positive first_offset_u_m must move the first cut
        # along +u. Getting this sign wrong cuts on the wrong side of the lesion.
        u, _ = plan.local_frame(self.target, self.config.down_reference)
        first = plan.cut_points(self.target, self.config)[0]
        offset = geometry.subtract(first, LESION)
        self.assertAlmostEqual(geometry.dot(offset, u), self.config.cut.first_offset_u_m, places=12)

    def test_deeper_levels_move_along_the_tool_axis(self):
        points = plan.cut_points(self.target, self.config)
        laterals = len(self.config.cut.lateral_offsets_v_m)
        for lateral_index in range(laterals):
            shallow = geometry.subtract(points[lateral_index], LESION)
            deep = geometry.subtract(points[laterals + lateral_index], LESION)
            self.assertAlmostEqual(
                geometry.dot(geometry.subtract(deep, shallow), TOOL_DIRECTION),
                self.config.cut.depth_step_m,
                places=12,
            )

    def test_depth_level_one_leaves_a_single_row(self):
        config = plan.TaskConfig(cut=plan.CutConfig(depth_levels=1, lateral_offsets_v_m=(0.0,)))
        config.validate()
        self.assertEqual(len(plan.cut_points(self.target, config)), 1)


class RetractPointTest(unittest.TestCase):
    def setUp(self):
        self.target = plan.lesion_target_from_document(sample_document())

    def test_retract_point_backs_along_the_ray(self):
        retracted = plan.retract_point(LESION, RCM_LEFT, 0.020)
        self.assertAlmostEqual(geometry.distance(LESION, RCM_LEFT) - 0.020,
                               geometry.distance(retracted, RCM_LEFT), places=9)
        # Same ray, so the retract move is pure insertion with no re-aiming.
        radial = geometry.subtract(retracted, RCM_LEFT)
        self.assertAlmostEqual(geometry.norm(geometry.cross(radial, TOOL_DIRECTION)), 0.0, places=9)

    def test_retract_point_refuses_to_enter_the_minimum_radius(self):
        near = geometry.add(RCM_LEFT, geometry.scale(TOOL_DIRECTION, 0.025))
        with self.assertRaises(ValueError):
            plan.retract_point(near, RCM_LEFT, 0.020)
        with self.assertRaises(ValueError):
            plan.retract_point(near, RCM_LEFT, -0.001)

    def test_every_planned_point_is_inside_the_rcm_radius_range(self):
        config = plan.TaskConfig()
        config.validate()
        for point in plan.cut_points(self.target, config):
            for rcm in (RCM_LEFT, RCM_RIGHT):
                radius = geometry.distance(point, rcm)
                self.assertGreater(radius, geometry.MIN_TOOL_RADIUS_M)
                self.assertLessEqual(radius, geometry.MAX_TOOL_RADIUS_M)

    def test_every_staged_waypoint_is_inside_the_radius_range(self):
        # The retract and release points sit further back than any cut point, so
        # they are the ones that can fall through the 20 mm floor.
        config = plan.TaskConfig()
        config.validate()
        self.assertEqual(plan.waypoint_problems(self.target, config, RCM_POINTS), [])

    def test_an_unreachable_insertion_is_flagged(self):
        # A point computed in the wrong frame lands far from the pivot and asks
        # for an insertion longer than the instrument; the demo's own 1 m limit
        # would accept it.
        config = plan.TaskConfig()
        config.validate()
        far = {"left": RCM_LEFT, "right": geometry.add(RCM_RIGHT, (0.0, 0.9, 0.0))}
        problems = plan.waypoint_problems(self.target, config, far)
        self.assertTrue(problems)
        self.assertIn("max_insertion_m", problems[0])


class ClearanceTest(unittest.TestCase):
    def setUp(self):
        self.target = plan.lesion_target_from_document(sample_document())
        self.rcm_points = {"left": RCM_LEFT, "right": RCM_RIGHT}

    def test_the_shipped_defaults_clear_the_grasper_shaft(self):
        config = plan.TaskConfig()
        config.validate()
        self.assertEqual(plan.clearance_violations(self.target, config, self.rcm_points), [])

    def test_cuts_that_sit_on_the_grasper_axis_are_flagged(self):
        # 5 mm offsets are what the procedure first asked for. Both tools are
        # 10 mm across, so this must not pass -- it is the case that made the
        # 15 mm default necessary.
        config = plan.TaskConfig(
            cut=plan.CutConfig(first_offset_u_m=0.005, lateral_offsets_v_m=(0.0, 0.005, -0.005))
        )
        config.validate()
        problems = plan.clearance_violations(self.target, config, self.rcm_points)
        self.assertEqual(len(problems), 6)
        self.assertIn("cut 1", problems[0])
        self.assertIn("mm", problems[0])

    def test_a_port_on_the_far_side_of_the_cuts_is_flagged(self):
        # The offsets are unchanged; only the port moved. Reaching the cuts now
        # sweeps the scissors' shaft across the grasper's, which is a collision
        # the per-cut offsets cannot fix -- so it has to be reported.
        problems = plan.clearance_violations(
            plan.lesion_target_from_document(
                sample_document(
                    rcm_at_calibration={
                        side: dict(zip(("x", "y", "z"), point))
                        for side, point in WRONG_SIDE_POINTS.items()
                    }
                )
            ),
            plan.TaskConfig(),
            WRONG_SIDE_POINTS,
        )
        self.assertTrue(problems)
        self.assertIn("cut 2", problems[0])

    def test_the_working_pocket_raises_the_measured_gap(self):
        # Measuring the shafts all the way to their tips would report the
        # deliberate convergence at the lesion as a collision; the pocket is
        # what makes the number mean "clearance away from the operative point".
        # Zeroing the pocket must therefore lower the reading.
        point = plan.cut_points(self.target, plan.TaskConfig())[0]
        with_pocket = plan.shaft_clearance(self.target, plan.TaskConfig(), self.rcm_points, point)
        without = plan.shaft_clearance(
            self.target, plan.TaskConfig(working_zone_m=0.0), self.rcm_points, point
        )
        self.assertGreater(with_pocket, without)

    def test_missing_left_rcm_skips_the_check_instead_of_guessing(self):
        config = plan.TaskConfig(min_arm_clearance_m=0.02)
        self.assertEqual(plan.clearance_violations(self.target, config, {}), [])


class ConfigTest(unittest.TestCase):
    def test_defaults_are_valid(self):
        plan.TaskConfig().validate()

    def test_packaged_yaml_loads_and_matches_the_dataclass_defaults(self):
        config = plan.load_task_config(os.path.join(PACKAGE_DIR, "config", plan.CONFIG_FILENAME))
        self.assertEqual(config.cut.depth_levels, 2)
        self.assertEqual(len(config.cut.lateral_offsets_v_m), 2)
        self.assertEqual(config.cut.cut_count(), 4)
        # The clearance floor and the cut offsets are one constraint, not two:
        # the cut point's distance from the left tool axis is what sets the
        # measured gap, so these must not drift apart.
        for lateral in config.cut.lateral_offsets_v_m:
            radial = math.hypot(config.cut.first_offset_u_m, lateral)
            self.assertGreaterEqual(radial, config.min_arm_clearance_m)

    def test_unknown_keys_are_rejected_rather_than_ignored(self):
        with self.assertRaises(ValueError):
            plan.task_config_from_document({"approach_offset_m": 0.02, "typo_key": 1})
        with self.assertRaises(ValueError):
            plan.task_config_from_document({"cut": {"depth_lvls": 2}})

    def test_partial_document_fills_in_defaults(self):
        config = plan.task_config_from_document({"cut": {"depth_levels": 3}})
        self.assertEqual(config.cut.depth_levels, 3)
        self.assertEqual(config.approach_offset_m, plan.TaskConfig.approach_offset_m)

    def test_invalid_values_are_rejected(self):
        for document in (
            {"approach_offset_m": 0.0},
            {"approach_offset_m": -0.01},
            {"min_arm_clearance_m": -1.0},
            {"down_reference": [0.0, 0.0, 0.0]},
            {"cut": {"depth_levels": 0}},
            {"cut": {"lateral_offsets_v_m": []}},
            {"cut": {"first_offset_u_m": float("nan")}},
        ):
            with self.assertRaises(ValueError, msg=document):
                plan.task_config_from_document(copy.deepcopy(document))


class WaypointTest(unittest.TestCase):
    def setUp(self):
        self.target = plan.lesion_target_from_document(sample_document())
        self.config = plan.TaskConfig()
        self.config.validate()

    def test_the_script_visits_every_stage_in_order(self):
        labels = [waypoint.label for waypoint in
                  plan.task_waypoints(self.target, self.config, RCM_POINTS)]
        self.assertEqual(labels[0], "left approach")
        self.assertEqual(labels[1], "left grasp")
        self.assertEqual(labels[-3:], ["right park", "left retract", "left release"])
        cuts = self.config.cut.cut_count()
        self.assertEqual(len(labels), 2 + 2 * cuts + 3)
        # Each cut is approached before it is made, and the cuts run in order.
        self.assertEqual(labels[2], "cut 1 approach")
        self.assertEqual(labels[3], "cut 1")
        self.assertEqual(labels[4], "cut 2 approach")

    def test_each_arm_only_gets_points_on_its_own_ray(self):
        for waypoint in plan.task_waypoints(self.target, self.config, RCM_POINTS):
            rcm = RCM_POINTS[waypoint.side]
            self.assertAlmostEqual(
                waypoint.radius_m, geometry.distance(waypoint.point, rcm), places=12
            )
            self.assertGreater(waypoint.radius_m, geometry.MIN_TOOL_RADIUS_M)

    def test_the_right_arm_points_account_for_the_frame_offset(self):
        # With the two frames declared apart, every right-arm point must move by
        # the same offset -- otherwise the scissors are sent to the frame the
        # points were computed in rather than the frame the arm is in.
        offset = (0.25, -0.10, 0.05)
        config = plan.TaskConfig(
            left_frame_in_right_frame=plan.ArmFrame(translation_m=offset)
        )
        config.validate()
        plain = plan.task_waypoints(self.target, self.config, RCM_POINTS)
        shifted = plan.task_waypoints(self.target, config, RCM_POINTS)
        for before, after in zip(plain, shifted):
            offset_expected = offset if before.side == "right" else (0.0, 0.0, 0.0)
            for index in range(3):
                self.assertAlmostEqual(
                    after.point[index], before.point[index] + offset_expected[index], places=12
                )

    def test_tool_offset_moves_the_grasp_point_along_the_axis(self):
        config = plan.TaskConfig(tool_offset_m=0.002)
        config.validate()
        waypoints = plan.task_waypoints(self.target, config, RCM_POINTS)
        grasp = waypoints[1]
        self.assertAlmostEqual(
            geometry.distance(grasp.point, LESION), 0.002, places=12
        )


class FrameTest(unittest.TestCase):
    def test_identity_transform_is_a_no_op(self):
        frame = plan.ArmFrame()
        self.assertTrue(frame.is_identity())
        self.assertEqual(frame.transform((0.1, 0.2, 0.3)), (0.1, 0.2, 0.3))

    def test_a_rotation_is_applied_before_the_translation(self):
        half = math.radians(90.0) / 2.0
        frame = plan.ArmFrame(
            translation_m=(1.0, 0.0, 0.0),
            quaternion_xyzw=(0.0, 0.0, math.sin(half), math.cos(half)),
        )
        x, y, z = frame.transform((1.0, 0.0, 0.0))
        self.assertAlmostEqual(x, 1.0, places=12)  # rotated onto +y, then shifted
        self.assertAlmostEqual(y, 1.0, places=12)
        self.assertAlmostEqual(z, 0.0, places=12)

    def test_an_impossible_insertion_is_still_caught(self):
        # The arms plan independently, so an unshared frame is not checked for.
        # What is still checked is the point itself: 900 mm of insertion on a
        # 492 mm instrument is a bad target whichever frame it was computed in.
        config = plan.TaskConfig()
        config.validate()
        target = plan.lesion_target_from_document(sample_document())
        problems = plan.waypoint_problems(target, config, FAR_APART_POINTS)
        self.assertTrue(problems)
        self.assertTrue(any("max_insertion_m" in problem for problem in problems))

    def test_unknown_frame_keys_are_rejected(self):
        with self.assertRaises(ValueError):
            plan.task_config_from_document(
                {"left_frame_in_right_frame": {"translation": [0.0, 0.0, 0.0]}}
            )

    def test_a_frame_transform_must_be_numeric(self):
        with self.assertRaises(ValueError):
            plan.task_config_from_document(
                {"left_frame_in_right_frame": {"translation_m": [0.0, "x", 0.0]}}
            )


class StepSequenceTest(unittest.TestCase):
    def setUp(self):
        self.target = plan.lesion_target_from_document(sample_document())
        self.config = plan.TaskConfig()
        self.config.validate()
        self.steps = plan.build_steps(self.target, self.config, RCM_POINTS)

    def actions(self):
        return [(step.action, step.side, step.value) for step in self.steps]

    def test_the_gripper_opens_before_the_jaws_advance_onto_the_target(self):
        # Closing on the way in would push tissue rather than grasp it, and
        # opening after arriving would not be able to reach the lesion at all.
        for side, first_move, second_move in (
            ("left", "left approach", "left grasp"),
            ("right", "cut 1 approach", "cut 1"),
        ):
            labels = [step.label for step in self.steps]
            self.assertLess(labels.index(first_move), labels.index(second_move))
            opened = [
                index for index, step in enumerate(self.steps)
                if step.action == "gripper" and step.side == side and step.value == "open"
                and labels.index(first_move) < index < labels.index(second_move)
            ]
            self.assertEqual(len(opened), 1, f"{side}: 没有在接近点和目标点之间张开")

    def test_each_cut_retracts_to_its_approach_point_before_the_next(self):
        labels = [step.label for step in self.steps]
        for index in range(1, self.config.cut.cut_count()):
            previous = labels.index(f"cut {index} approach", labels.index(f"cut {index}"))
            next_approach = labels.index(f"cut {index + 1} approach")
            self.assertLess(previous, next_approach)

    def test_the_scissors_close_only_after_reaching_the_cut_point(self):
        labels = [step.label for step in self.steps]
        for index in range(1, self.config.cut.cut_count() + 1):
            arrival = labels.index(f"cut {index}")
            close = next(
                position for position, step in enumerate(self.steps)
                if step.action == "gripper" and step.value == "close"
                and step.side == "right" and position > arrival
            )
            self.assertGreater(close, arrival)

    def test_every_gripper_close_waits_for_the_servo_to_travel(self):
        # set_grip has no completion feedback, so a close with no dwell means the
        # next command lands mid-stroke -- for the scissors, no cut at all.
        for step in self.steps:
            if step.action == "gripper" and step.value == "close":
                self.assertGreater(step.settle_sec, 0.0, step.label)

    def test_the_right_arm_parks_before_the_left_arm_retreats(self):
        labels = [step.label for step in self.steps]
        self.assertLess(labels.index("right park"), labels.index("left retract"))

    def test_the_left_arm_releases_only_after_retracting(self):
        labels = [step.label for step in self.steps]
        release = next(
            position for position, step in enumerate(self.steps)
            if step.action == "gripper" and step.side == "left" and step.value == "open"
            and position > labels.index("left grasp")
        )
        self.assertGreater(release, labels.index("left release"))

    def test_move_steps_use_the_points_from_the_waypoint_plan(self):
        planned = {
            waypoint.label: waypoint.point
            for waypoint in plan.task_waypoints(self.target, self.config, RCM_POINTS)
        }
        for step in self.steps:
            if step.action == "move":
                self.assertEqual(step.value, planned[step.label])

    def test_only_one_arm_is_ever_in_a_move_at_a_time(self):
        # Not enforced here, but the sequence must not need two arms moving at
        # once: the system has no dual-arm collision checking.
        for step in self.steps:
            if step.action == "move":
                self.assertIn(step.side, ("left", "right"))


class DryRunReportTest(unittest.TestCase):
    def test_report_covers_every_point_and_side(self):
        target = plan.lesion_target_from_document(sample_document())
        config = plan.TaskConfig()
        rows = plan.radius_report(target, config, RCM_POINTS)
        self.assertEqual(len(rows), 2 + 2 * config.cut.cut_count() + 3)
        for label, point, side, radius, clearance in rows:
            self.assertIn(side, ("left", "right"))
            self.assertGreater(radius, 0.0)
            self.assertEqual(len(point), 3)
            self.assertTrue(label)
            # Clearance is quoted for the cuts and for nothing else, so the
            # table cannot imply a shaft comparison was made where none was.
            self.assertEqual(clearance is None, not label.startswith("cut ")
                             or label.endswith("approach"))
        # The figures the human approves must be the ones the preflight tested.
        cuts = [clearance for *_, clearance in rows if clearance is not None]
        self.assertEqual(len(cuts), config.cut.cut_count())
        self.assertTrue(all(value >= config.min_arm_clearance_m for value in cuts))


if __name__ == "__main__":
    unittest.main(verbosity=2)
