#!/usr/bin/env python3
"""Unit tests for mis_perception.lesion_frame. No ROS, no hardware.

Run with:  /usr/bin/python3 test/test_lesion_frame.py
"""

import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from mis_perception import lesion_frame  # noqa: E402
from mis_perception.intrinsics import Intrinsics  # noqa: E402

WIDTH, HEIGHT = 640, 480
INTR = Intrinsics(fx=600.0, fy=600.0, cx=320.0, cy=240.0)


def plane_depth(gx: float = 0.0, gy: float = 0.0, z0: float = 0.20) -> np.ndarray:
    """Depth of the plane P_z = z0 + gx*P_x + gy*P_y, sampled per pixel.

    Rays are intersected with the plane in 3D rather than perturbing the depth
    values, so a tilted case is a real plane and not an approximation.
    """
    u = np.arange(WIDTH, dtype=np.float64)[None, :]
    v = np.arange(HEIGHT, dtype=np.float64)[:, None]
    rx = (u - INTR.cx) / INTR.fx
    ry = (v - INTR.cy) / INTR.fy
    denom = 1.0 - gx * rx - gy * ry
    t = z0 / denom
    return (t * 1.0).astype(np.float32)


def disk_lesion(center=(340, 250), radius=26.0) -> np.ndarray:
    yy, xx = np.indices((HEIGHT, WIDTH))
    return ((xx - center[0]) ** 2 + (yy - center[1]) ** 2) <= radius ** 2


def domed_depth(mask: np.ndarray, height_m: float, base: np.ndarray) -> np.ndarray:
    """Raise the masked region into a dome, tallest at its centre.

    A dome rather than a flat-topped plug, so the height range across the
    lesion is a real quantity to assert against.
    """
    depth = base.copy()
    yy, xx = np.indices(mask.shape)
    ys, xs = np.nonzero(mask)
    cx, cy = float(np.mean(xs)), float(np.mean(ys))
    radius = max(1.0, float(np.sqrt(np.count_nonzero(mask) / np.pi)))
    rr = np.sqrt((xx - cx) ** 2 + (yy - cy) ** 2) / radius
    rise = height_m * np.clip(1.0 - rr ** 2, 0.0, 1.0)
    depth[mask] = depth[mask] - rise[mask]
    return depth


class BuildLocalFrameTest(unittest.TestCase):
    def test_flat_plane_measures_dome_height(self):
        mask = disk_lesion()
        bump = 0.004  # 4 mm proud of the surrounding tissue
        depth = domed_depth(mask, bump, plane_depth())

        result, cut_plan = lesion_frame.build_local_frame_from_mask(
            mask, depth, INTR, min_depth_m=0.05, max_depth_m=0.70
        )

        # The fitted normal is the camera z axis for a flat plane, and the sign
        # convention must point it at the protrusion, i.e. toward the camera.
        self.assertAlmostEqual(abs(float(result.z_axis_camera[2])), 1.0, places=3)
        self.assertLess(float(result.z_axis_camera[2]), 0.0)
        # Height is measured from the surrounding plane, so the dome's own
        # variation and its apex both come out at the dome height.
        self.assertAlmostEqual(result.height_range_m, bump, delta=0.001)
        self.assertAlmostEqual(float(cut_plan["apex_height_mm"]), bump * 1000.0, delta=2.0)

    def test_flat_topped_bump_has_no_range_but_still_has_apex_height(self):
        mask = disk_lesion()
        bump = 0.004
        depth = plane_depth().copy()
        depth[mask] = 0.20 - bump

        result, cut_plan = lesion_frame.build_local_frame_from_mask(
            mask, depth, INTR, min_depth_m=0.05, max_depth_m=0.70
        )

        # A uniformly raised disk has no internal relief, so only the apex
        # height above the fitted plane is meaningful.
        self.assertAlmostEqual(result.height_range_m, 0.0, delta=0.0005)
        self.assertAlmostEqual(float(cut_plan["apex_height_mm"]), bump * 1000.0, delta=1.5)

    def test_axes_are_orthonormal_and_right_handed(self):
        depth = plane_depth(gx=0.25, gy=-0.15)
        mask = disk_lesion()

        result, _ = lesion_frame.build_local_frame_from_mask(
            mask, depth, INTR, min_depth_m=0.05, max_depth_m=0.70
        )

        rotation = np.column_stack(
            [result.x_axis_camera, result.y_axis_camera, result.z_axis_camera]
        )
        np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-5)
        self.assertAlmostEqual(float(np.linalg.det(rotation)), 1.0, places=5)

    def test_tilted_plane_recovers_the_normal(self):
        gx, gy = 0.25, -0.15
        depth = plane_depth(gx=gx, gy=gy)
        mask = disk_lesion()

        result, _ = lesion_frame.build_local_frame_from_mask(
            mask, depth, INTR, min_depth_m=0.05, max_depth_m=0.70
        )

        # Surface z = z0 + gx*x + gy*y  =>  normal ~ (-gx, -gy, 1).
        expected = np.array([-gx, -gy, 1.0])
        expected /= np.linalg.norm(expected)
        self.assertGreater(abs(float(np.dot(result.z_axis_camera, expected))), 0.995)

    def test_cut_plan_offsets_follow_the_convention(self):
        depth = plane_depth().copy()
        mask = disk_lesion()
        depth[mask] = 0.20 - 0.004

        result, cut_plan = lesion_frame.build_local_frame_from_mask(
            mask,
            depth,
            INTR,
            min_depth_m=0.05,
            max_depth_m=0.70,
            approach_height_m=0.015,
            cut_depth_m=0.001,
            voxel_size_m=0.0,
        )

        # The cut target sits below the apex, and the pre-cut point sits above
        # the cut target along +local Z, which is the approach direction.
        apex = np.array(cut_plan["apex_local_m"])
        target = np.array(cut_plan["cut_target_local_m"])
        pre_cut = np.array(cut_plan["pre_cut_local_m"])
        self.assertAlmostEqual(float(target[2]), max(0.0, float(apex[2]) - 0.001), places=6)
        self.assertAlmostEqual(float(pre_cut[2] - target[2]), 0.015, places=6)

        # Tool +Z must aim back into the tissue, i.e. along -local Z.
        tool_z_local = np.array(cut_plan["tool_approach_direction_local"])
        np.testing.assert_allclose(tool_z_local, [0.0, 0.0, -1.0], atol=1e-6)
        approach_camera = np.array(cut_plan["tool_approach_direction_camera"])
        self.assertAlmostEqual(float(np.linalg.norm(approach_camera)), 1.0, places=5)

    def test_camera_points_round_trip_through_the_local_frame(self):
        depth = plane_depth(gx=0.2, gy=0.1).copy()
        mask = disk_lesion()
        depth[mask] = depth[mask] - 0.003

        result, cut_plan = lesion_frame.build_local_frame_from_mask(
            mask, depth, INTR, min_depth_m=0.05, max_depth_m=0.70
        )

        # apex_camera is apex_local pushed through T_camera_local, so mapping it
        # back with T_local_camera must return the local apex.
        apex_local = np.array(cut_plan["apex_local_m"])
        apex_camera = np.array(cut_plan["apex_camera_m"])
        np.testing.assert_allclose(
            lesion_frame.transform_points(apex_camera[None, :], result.T_local_camera)[0],
            apex_local,
            atol=1e-4,
        )

    def test_voxel_count_is_reported_and_can_be_disabled(self):
        depth = plane_depth().copy()
        mask = disk_lesion()
        depth[mask] = 0.20 - 0.004

        with_voxels, _ = lesion_frame.build_local_frame_from_mask(
            mask, depth, INTR, min_depth_m=0.05, max_depth_m=0.70, voxel_size_m=0.0015
        )
        without_voxels, _ = lesion_frame.build_local_frame_from_mask(
            mask, depth, INTR, min_depth_m=0.05, max_depth_m=0.70, voxel_size_m=0.0
        )

        self.assertGreater(with_voxels.voxel_occupied, 0)
        self.assertEqual(without_voxels.voxel_occupied, 0)

    def test_too_few_points_raises_instead_of_returning_a_partial_frame(self):
        depth = plane_depth()
        mask = disk_lesion(radius=3.0)

        with self.assertRaises(lesion_frame.LesionFrameUnavailable):
            lesion_frame.build_local_frame_from_mask(
                mask, depth, INTR, min_depth_m=0.05, max_depth_m=0.70
            )

    def test_empty_mask_raises(self):
        depth = plane_depth()
        with self.assertRaises(lesion_frame.LesionFrameUnavailable):
            lesion_frame.build_local_frame_from_mask(
                np.zeros((HEIGHT, WIDTH), dtype=bool), depth, INTR,
                min_depth_m=0.05, max_depth_m=0.70,
            )

    def test_no_valid_depth_raises(self):
        depth = np.zeros((HEIGHT, WIDTH), dtype=np.float32)
        with self.assertRaises(lesion_frame.LesionFrameUnavailable):
            lesion_frame.build_local_frame_from_mask(
                disk_lesion(), depth, INTR, min_depth_m=0.05, max_depth_m=0.70
            )


class RansacPlaneTest(unittest.TestCase):
    def test_outliers_do_not_move_the_plane(self):
        rng = np.random.default_rng(0)
        inliers = np.column_stack(
            (rng.uniform(-0.05, 0.05, 400), rng.uniform(-0.05, 0.05, 400), np.full(400, 0.20))
        ).astype(np.float32)
        outliers = np.column_stack(
            (rng.uniform(-0.05, 0.05, 120), rng.uniform(-0.05, 0.05, 120), rng.uniform(0.30, 0.40, 120))
        ).astype(np.float32)
        points = np.vstack([inliers, outliers])

        _, normal, inlier_points = lesion_frame.fit_plane_ransac(points, 0.0025, 250)

        self.assertGreater(abs(float(normal[2])), 0.99)
        self.assertLess(inlier_points.shape[0], points.shape[0])

    def test_too_few_points_raises(self):
        with self.assertRaises(lesion_frame.LesionFrameUnavailable):
            lesion_frame.fit_plane_ransac(np.zeros((5, 3), dtype=np.float32), 0.0025, 50)


class QuaternionTest(unittest.TestCase):
    def test_identity_rotation(self):
        quaternion = lesion_frame.rotation_to_quaternion(np.eye(3))
        np.testing.assert_allclose(quaternion, [0.0, 0.0, 0.0, 1.0], atol=1e-9)

    def test_round_trips_through_a_rotation_matrix(self):
        axis = np.array([0.3, -0.5, 0.8])
        axis /= np.linalg.norm(axis)
        angle = 0.7
        cross = np.array(
            [
                [0.0, -axis[2], axis[1]],
                [axis[2], 0.0, -axis[0]],
                [-axis[1], axis[0], 0.0],
            ]
        )
        rotation = np.eye(3) + np.sin(angle) * cross + (1.0 - np.cos(angle)) * (cross @ cross)

        x, y, z, w = lesion_frame.rotation_to_quaternion(rotation)

        # Rebuild the matrix with the standard quaternion formula and compare.
        rebuilt = np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
            ]
        )
        np.testing.assert_allclose(rebuilt, rotation, atol=1e-9)


if __name__ == "__main__":
    unittest.main(verbosity=2)
