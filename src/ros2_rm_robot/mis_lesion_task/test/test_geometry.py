#!/usr/bin/env python3
"""Unit tests for mis_lesion_task.geometry. No ROS, no hardware.

Run with:  /usr/bin/python3 test/test_geometry.py
"""

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from mis_lesion_task import geometry  # noqa: E402


def axis_angle(a, b):
    return math.acos(max(-1.0, min(1.0, geometry.dot(a, b))))


class LesionFromTipTest(unittest.TestCase):
    def test_depth_moves_along_the_tool_axis(self):
        tip = (0.30, 0.10, 0.05)
        axis = geometry.normalize_vector((0.0, 0.0, -1.0))
        lesion = geometry.lesion_from_tip(tip, axis, 0.005)
        self.assertAlmostEqual(lesion[0], 0.30)
        self.assertAlmostEqual(lesion[1], 0.10)
        self.assertAlmostEqual(lesion[2], 0.045)

    def test_depth_increases_the_radius_by_exactly_that_much(self):
        # The tool axis passes through the RCM pivot, so going deeper along it
        # is the same as increasing the tip radius.
        rcm = (0.20, 0.30, 0.18)
        tip = (0.28, 0.34, 0.10)
        axis = geometry.normalize_vector(geometry.subtract(tip, rcm))
        radius_before = geometry.distance(tip, rcm)
        lesion = geometry.lesion_from_tip(tip, axis, 0.005)
        self.assertAlmostEqual(
            geometry.distance(lesion, rcm), radius_before + 0.005, places=9
        )

    def test_rejects_non_finite_input(self):
        with self.assertRaises(ValueError):
            geometry.lesion_from_tip((0.0, 0.0, float("nan")), (0, 0, 1), 0.005)
        with self.assertRaises(ValueError):
            geometry.lesion_from_tip((0.0, 0.0, 0.0), (0, 0, 1), float("inf"))


class LocalFrameTest(unittest.TestCase):
    def test_frame_is_orthonormal_and_right_handed(self):
        axis = geometry.normalize_vector((0.2, -0.3, -0.9))
        u, v = geometry.local_frame(axis)
        self.assertAlmostEqual(geometry.norm(u), 1.0, places=9)
        self.assertAlmostEqual(geometry.norm(v), 1.0, places=9)
        self.assertAlmostEqual(geometry.dot(u, axis), 0.0, places=9)
        self.assertAlmostEqual(geometry.dot(v, axis), 0.0, places=9)
        self.assertAlmostEqual(geometry.dot(u, v), 0.0, places=9)
        for index in range(3):
            self.assertAlmostEqual(v[index], geometry.cross(axis, u)[index], places=9)

    def test_parallel_reference_is_rejected(self):
        # With the reference parallel to the tool axis nothing survives the
        # projection, so it must raise rather than pick an arbitrary side.
        with self.assertRaises(ValueError):
            geometry.local_frame((0.0, 0.0, 1.0), down_reference=(0.0, 0.0, 1.0))

    def test_u_is_the_perpendicular_component_of_the_reference(self):
        axis = geometry.normalize_vector((1.0, 0.0, 0.0))
        u, _ = geometry.local_frame(axis, down_reference=(0.0, 0.0, -1.0))
        self.assertAlmostEqual(u[0], 0.0, places=9)
        self.assertAlmostEqual(u[1], 0.0, places=9)
        self.assertAlmostEqual(u[2], -1.0, places=9)

    def test_a_nearly_parallel_reference_is_rejected_not_merely_warned(self):
        # A near-vertical tool with a world-vertical reference is the common
        # transabdominal pose. There is no way to tell which side is "below"
        # there, so silently returning an almost-arbitrary direction would cut
        # on an unintended side.
        axis = geometry.normalize_vector((0.02, 0.01, -1.0))
        with self.assertRaises(ValueError) as raised:
            geometry.local_frame(axis, down_reference=(0.0, 0.0, -1.0))
        self.assertIn("down_reference", str(raised.exception))

    def test_reference_sine_measures_how_well_conditioned_below_is(self):
        axis = geometry.normalize_vector((0.0, 0.0, -1.0))
        self.assertAlmostEqual(
            geometry.reference_sine(axis, (0.0, -1.0, 0.0)), 1.0, places=9
        )
        self.assertAlmostEqual(
            geometry.reference_sine(axis, (0.0, 0.0, -1.0)), 0.0, places=9
        )
        self.assertAlmostEqual(
            geometry.reference_sine(axis, (0.0, math.sin(0.4), -math.cos(0.4))),
            math.sin(0.4),
            places=9,
        )


class RcmPoseTest(unittest.TestCase):
    RCM = (0.30, 0.60, 0.18)
    CURRENT_Q = (0.0, 0.0, 0.0, 1.0)

    def test_tip_lands_on_the_ray_through_the_pivot(self):
        target = (0.34, 0.57, 0.11)
        position, _ = geometry.rcm_pose(self.RCM, target, self.CURRENT_Q)
        radial = geometry.subtract(position, self.RCM)
        target_radial = geometry.subtract(target, self.RCM)
        # Cross product vanishes when the tip is on the same ray as the target.
        self.assertAlmostEqual(geometry.norm(geometry.cross(radial, target_radial)), 0.0, places=9)

    def test_tip_reaches_an_on_ray_target_exactly(self):
        # Aiming from the pivot means any point is reachable exactly, which is
        # what lets a perpendicularly offset cut point be commanded as a point.
        target = (0.34, 0.57, 0.11)
        direction = geometry.normalize_vector(geometry.subtract(target, self.RCM))
        on_ray = geometry.add(self.RCM, geometry.scale(direction, 0.09))
        position, _ = geometry.rcm_pose(self.RCM, on_ray, self.CURRENT_Q)
        self.assertAlmostEqual(geometry.distance(position, on_ray), 0.0, places=9)

    def test_tool_axis_ends_up_pointing_at_the_target(self):
        target = (0.34, 0.57, 0.11)
        _, quaternion = geometry.rcm_pose(self.RCM, target, self.CURRENT_Q)
        axis = geometry.tool_axis_from_quaternion(quaternion)
        expected = geometry.normalize_vector(geometry.subtract(target, self.RCM))
        for index in range(3):
            self.assertAlmostEqual(axis[index], expected[index], places=9)

    def test_radius_bounds_are_enforced(self):
        for radius in (0.005, 1.5):
            direction = geometry.normalize_vector((1.0, 0.0, 0.0))
            target = geometry.add(self.RCM, geometry.scale(direction, radius))
            with self.assertRaises(ValueError):
                geometry.rcm_pose(self.RCM, target, self.CURRENT_Q)

    def test_roll_rotates_about_the_tool_axis_only(self):
        target = (0.34, 0.57, 0.11)
        _, plain = geometry.rcm_pose(self.RCM, target, self.CURRENT_Q)
        _, rolled = geometry.rcm_pose(self.RCM, target, self.CURRENT_Q, roll_rad=math.radians(30.0))
        for quaternion in (plain, rolled):
            axis = geometry.tool_axis_from_quaternion(quaternion)
            expected = geometry.normalize_vector(geometry.subtract(target, self.RCM))
            for index in range(3):
                self.assertAlmostEqual(axis[index], expected[index], places=9)


class StepTowardTest(unittest.TestCase):
    def test_step_is_capped_at_the_limit(self):
        start = (0.0, 0.0, 1.0)
        goal = geometry.normalize_vector(
            (0.0, math.sin(math.radians(30.0)), math.cos(math.radians(30.0)))
        )
        step = geometry.step_toward(start, goal, math.radians(5.0))
        self.assertAlmostEqual(axis_angle(start, step), math.radians(5.0), places=9)

    def test_step_snaps_to_the_goal_when_it_is_nearer(self):
        start = (0.0, 0.0, 1.0)
        goal = geometry.normalize_vector(
            (0.0, math.sin(math.radians(2.0)), math.cos(math.radians(2.0)))
        )
        step = geometry.step_toward(start, goal, math.radians(5.0))
        self.assertAlmostEqual(axis_angle(step, goal), 0.0, places=12)

    def test_a_zero_step_is_rejected(self):
        with self.assertRaises(ValueError):
            geometry.step_toward((0, 0, 1), (0, 1, 0), 0.0)


class ClampTowardTest(unittest.TestCase):
    def test_clamped_when_far(self):
        self.assertAlmostEqual(geometry.clamp_toward(0.200, 0.230, 0.008), 0.208, places=12)
        self.assertAlmostEqual(geometry.clamp_toward(0.230, 0.200, 0.008), 0.222, places=12)

    def test_snaps_when_inside_the_step(self):
        self.assertAlmostEqual(geometry.clamp_toward(0.200, 0.205, 0.008), 0.205, places=12)

    def test_a_zero_step_is_rejected(self):
        with self.assertRaises(ValueError):
            geometry.clamp_toward(0.2, 0.3, 0.0)


class OutsideSphereTest(unittest.TestCase):
    def test_a_segment_that_misses_the_sphere_comes_back_whole(self):
        pieces = geometry.segment_outside_sphere((-1.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 5.0, 0.0), 1.0)
        self.assertEqual(len(pieces), 1)
        self.assertAlmostEqual(geometry.distance(pieces[0][0], (-1.0, 0.0, 0.0)), 0.0, places=12)
        self.assertAlmostEqual(geometry.distance(pieces[0][1], (1.0, 0.0, 0.0)), 0.0, places=12)

    def test_a_segment_ending_inside_keeps_only_its_outside_head(self):
        # The common case: a tool's shaft runs from its port into the working
        # pocket. Only the part before it enters is left to compare.
        pieces = geometry.segment_outside_sphere((0.0, 2.0, 0.0), (0.0, 0.1, 0.0), (0.0, 0.0, 0.0), 1.0)
        self.assertEqual(len(pieces), 1)
        self.assertAlmostEqual(geometry.distance(pieces[0][0], (0.0, 2.0, 0.0)), 0.0, places=12)
        self.assertAlmostEqual(geometry.distance(pieces[0][1], (0.0, 1.0, 0.0)), 0.0, places=12)

    def test_a_segment_passing_through_gives_the_two_outside_ends(self):
        pieces = geometry.segment_outside_sphere(
            (-2.0, 0.0, 0.0), (2.0, 0.0, 0.0), (0.0, 0.0, 0.0), 1.0
        )
        self.assertEqual(len(pieces), 2)
        self.assertAlmostEqual(pieces[0][1][0], -1.0, places=12)
        self.assertAlmostEqual(pieces[1][0][0], 1.0, places=12)
        for start, end in pieces:
            self.assertGreaterEqual(geometry.distance(start, (0.0, 0.0, 0.0)), 1.0 - 1e-12)
            self.assertGreaterEqual(geometry.distance(end, (0.0, 0.0, 0.0)), 1.0 - 1e-12)

    def test_a_segment_entirely_inside_is_dropped(self):
        pieces = geometry.segment_outside_sphere(
            (-0.5, 0.0, 0.0), (0.5, 0.0, 0.0), (0.0, 0.0, 0.0), 1.0
        )
        self.assertEqual(pieces, [])

    def test_a_tangent_touch_keeps_the_whole_segment(self):
        # Grazing the surface is not entering it; the piece must survive.
        pieces = geometry.segment_outside_sphere(
            (-1.0, 1.0, 0.0), (1.0, 1.0, 0.0), (0.0, 0.0, 0.0), 1.0
        )
        self.assertEqual(len(pieces), 1)

    def test_every_piece_lies_outside_the_sphere(self):
        centre = (0.3, -0.2, 0.5)
        pieces = geometry.segment_outside_sphere((0.0, 0.0, 0.0), (0.6, -0.4, 1.0), centre, 0.2)
        self.assertTrue(pieces)
        for start, end in pieces:
            for fraction in (0.0, 0.25, 0.5, 0.75, 1.0):
                point = geometry.add(start, geometry.scale(geometry.subtract(end, start), fraction))
                self.assertGreaterEqual(geometry.distance(point, centre), 0.2 - 1e-12)


class SegmentDistanceTest(unittest.TestCase):
    def test_crossing_segments_touch(self):
        # Point-to-shaft distance cannot see this: both closest points are far
        # from either tip.
        gap = geometry.segment_segment_distance(
            (-1.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 1.0, 0.0)
        )
        self.assertAlmostEqual(gap, 0.0, places=12)

    def test_parallel_segments_report_their_offset(self):
        gap = geometry.segment_segment_distance(
            (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.005, 0.0), (1.0, 0.005, 0.0)
        )
        self.assertAlmostEqual(gap, 0.005, places=12)

    def test_skew_segments_measure_the_perpendicular_gap(self):
        gap = geometry.segment_segment_distance(
            (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.5, -1.0, 0.01), (0.5, 1.0, 0.01)
        )
        self.assertAlmostEqual(gap, 0.01, places=12)

    def test_segments_that_end_far_apart_measure_endpoint_to_endpoint(self):
        gap = geometry.segment_segment_distance(
            (0.0, 0.0, 0.0), (0.1, 0.0, 0.0), (0.3, 0.0, 0.0), (0.4, 0.0, 0.0)
        )
        self.assertAlmostEqual(gap, 0.2, places=12)

    def test_a_degenerate_segment_falls_back_to_point_to_segment(self):
        gap = geometry.segment_segment_distance(
            (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (-1.0, 0.005, 0.0), (1.0, 0.005, 0.0)
        )
        self.assertAlmostEqual(gap, 0.005, places=12)


class SplitWaypointsTest(unittest.TestCase):
    def test_every_step_respects_both_limits(self):
        start_axis = geometry.normalize_vector((0.0, 0.0, 1.0))
        goal_axis = geometry.normalize_vector((0.0, -math.sin(math.radians(30.0)), math.cos(math.radians(30.0))))
        max_angle = math.radians(5.0)
        max_radius_step = 0.008
        waypoints = geometry.split_waypoints(
            start_axis, 0.200, goal_axis, 0.230, max_angle, max_radius_step
        )

        previous_axis, previous_radius = start_axis, 0.200
        for axis, radius in waypoints:
            self.assertLessEqual(axis_angle(previous_axis, axis), max_angle + 1e-9)
            self.assertLessEqual(abs(radius - previous_radius), max_radius_step + 1e-9)
            previous_axis, previous_radius = axis, radius
        self.assertAlmostEqual(axis_angle(previous_axis, goal_axis), 0.0, places=9)
        self.assertAlmostEqual(previous_radius, 0.230, places=9)

    def test_pure_insertion_needs_no_tilt_steps(self):
        axis = geometry.normalize_vector((0.1, 0.2, 0.97))
        waypoints = geometry.split_waypoints(
            axis, 0.200, axis, 0.230, math.radians(5.0), 0.008
        )
        self.assertEqual(len(waypoints), 4)  # ceil(0.030 / 0.008)
        for step_axis, _ in waypoints:
            self.assertAlmostEqual(axis_angle(step_axis, axis), 0.0, places=9)

    def test_steps_are_capped_not_merely_approximated(self):
        # 80 degrees of tilt with a 8 degree cap must not be a single hop.
        start_axis = (0.0, 0.0, 1.0)
        goal_axis = geometry.normalize_vector(
            (0.0, math.sin(math.radians(80.0)), math.cos(math.radians(80.0)))
        )
        waypoints = geometry.split_waypoints(
            start_axis, 0.200, goal_axis, 0.200, math.radians(8.0), 0.010
        )
        self.assertEqual(len(waypoints), 10)
        self.assertAlmostEqual(axis_angle(start_axis, waypoints[0][0]), math.radians(8.0), places=9)

    def test_rejects_degenerate_limits(self):
        with self.assertRaises(ValueError):
            geometry.split_waypoints((0, 0, 1), 0.2, (0, 0, 1), 0.2, 0.0, 0.008)
        with self.assertRaises(ValueError):
            geometry.split_waypoints((0, 0, 1), 0.2, (0, 0, 1), 0.2, math.radians(5.0), 0.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
