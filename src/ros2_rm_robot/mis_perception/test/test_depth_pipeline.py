#!/usr/bin/env python3
"""Unit tests for the depth-side modules. No ROS, no hardware.

Covers mis_perception.geometry3d, mis_perception.depth_fusion and
mis_perception.depth_refine.

Run with:  /usr/bin/python3 test/test_depth_pipeline.py
"""

import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from mis_perception import depth_fusion, depth_refine, geometry3d  # noqa: E402
from mis_perception.intrinsics import Intrinsics  # noqa: E402

INTR = Intrinsics(fx=600.0, fy=600.0, cx=320.0, cy=240.0)


def blob_mask(shape=(120, 160), y0=40, y1=80, x0=50, x1=100) -> np.ndarray:
    mask = np.zeros(shape, dtype=bool)
    mask[y0:y1, x0:x1] = True
    return mask


class IntrinsicsTest(unittest.TestCase):
    def test_matrix_is_built_from_the_four_parameters(self):
        np.testing.assert_allclose(
            INTR.matrix,
            [[600.0, 0.0, 320.0], [0.0, 600.0, 240.0], [0.0, 0.0, 1.0]],
        )

    def test_rejects_degenerate_values(self):
        with self.assertRaises(ValueError):
            Intrinsics(fx=0.0, fy=600.0, cx=320.0, cy=240.0)
        with self.assertRaises(ValueError):
            Intrinsics(fx=600.0, fy=float("nan"), cx=320.0, cy=240.0)


class RobustMaskStatsTest(unittest.TestCase):
    def test_uniform_plane_lands_on_the_expected_point(self):
        depth = np.full((120, 160), 0.30, dtype=np.float32)
        mask = blob_mask()

        stats = geometry3d.robust_mask_stats(mask, depth, INTR, 0.03, 0.70)

        self.assertTrue(stats.valid)
        self.assertAlmostEqual(float(stats.median_camera_m[2]), 0.30, places=5)
        self.assertAlmostEqual(float(stats.depth_median_m), 0.30, places=5)
        self.assertAlmostEqual(float(stats.depth_mad_m), 0.0, places=6)
        self.assertAlmostEqual(stats.valid_ratio, 1.0, places=6)

    def test_background_outliers_do_not_drag_the_median(self):
        depth = np.full((120, 160), 0.30, dtype=np.float32)
        mask = blob_mask()
        # A slab of the mask sits on a far background layer, still inside the
        # depth window so it reaches the statistics rather than being filtered
        # out by the depth range up front.
        depth[40:50, 50:100] = 0.60

        stats = geometry3d.robust_mask_stats(mask, depth, INTR, 0.03, 0.70)

        self.assertTrue(stats.valid)
        self.assertAlmostEqual(float(stats.median_camera_m[2]), 0.30, delta=0.005)
        # The reported count covers the whole mask, while the MAD filter drops
        # the minority layer before the centroid is taken, so the centroid does
        # not get dragged onto the background.
        self.assertEqual(stats.valid_points, 2000)
        self.assertEqual(stats.filtered_points, 1500)
        self.assertAlmostEqual(float(stats.centroid_camera_m[2]), 0.30, delta=0.005)

    def test_layers_beyond_the_depth_window_never_reach_the_statistics(self):
        depth = np.full((120, 160), 0.30, dtype=np.float32)
        mask = blob_mask()
        depth[40:50, 50:100] = 0.95  # past max_depth_m

        stats = geometry3d.robust_mask_stats(mask, depth, INTR, 0.03, 0.70)

        self.assertTrue(stats.valid)
        # Only the 1500 in-window pixels are depth-valid at all.
        self.assertEqual(stats.valid_points, 1500)
        self.assertEqual(stats.filtered_points, 1500)
        self.assertAlmostEqual(float(stats.median_camera_m[2]), 0.30, places=5)

    def test_curved_surface_shows_a_centroid_median_gap(self):
        depth = np.full((120, 160), 0.30, dtype=np.float32)
        mask = blob_mask()
        # A surface curving away from the camera: depth grows with the square of
        # the distance from the mask's top edge, so the spread is asymmetric and
        # the MAD filter cannot collapse it back onto one layer.
        rows = (np.arange(40, 80, dtype=np.float32) - 40.0) / 40.0
        depth[40:80, 50:100] = (0.25 + 0.20 * rows ** 2)[:, None]

        stats = geometry3d.robust_mask_stats(mask, depth, INTR, 0.03, 0.70)

        self.assertTrue(stats.valid)
        gap = abs(float(stats.centroid_camera_m[2]) - float(stats.median_camera_m[2]))
        self.assertGreater(gap, 0.005)

    def test_too_few_valid_pixels_is_invalid_not_an_error(self):
        depth = np.zeros((120, 160), dtype=np.float32)
        stats = geometry3d.robust_mask_stats(blob_mask(), depth, INTR, 0.03, 0.70)
        self.assertFalse(stats.valid)
        self.assertIsNone(stats.median_camera_m)
        self.assertEqual(stats.valid_points, 0)

    def test_points_outside_the_depth_window_are_ignored(self):
        depth = np.full((120, 160), 1.50, dtype=np.float32)  # beyond max_depth_m
        stats = geometry3d.robust_mask_stats(blob_mask(), depth, INTR, 0.03, 0.70)
        self.assertFalse(stats.valid)

    def test_mask_to_points_projects_through_the_intrinsics(self):
        depth = np.full((120, 160), 0.50, dtype=np.float32)
        mask = np.zeros((120, 160), dtype=bool)
        mask[60, 80] = True  # 80 px right, 60 px below the principal point

        points = geometry3d.mask_to_points(mask, depth, INTR, 0.03, 0.70)

        self.assertEqual(points.shape, (1, 3))
        self.assertAlmostEqual(float(points[0, 0]), (80 - 320) * 0.50 / 600.0, places=6)
        self.assertAlmostEqual(float(points[0, 1]), (60 - 240) * 0.50 / 600.0, places=6)
        self.assertAlmostEqual(float(points[0, 2]), 0.50, places=6)

    def test_a_large_mask_reports_its_true_ratio_despite_the_sampling_cap(self):
        # mask_to_points caps how many points it projects. That cap must not leak
        # into valid_points / valid_ratio, or a big organ would look like a mask
        # that is mostly invalid depth.
        depth = np.full((400, 400), 0.30, dtype=np.float32)
        mask = np.ones((400, 400), dtype=bool)

        stats = geometry3d.robust_mask_stats(mask, depth, Intrinsics(600.0, 600.0, 200.0, 200.0), 0.03, 0.70)

        self.assertTrue(stats.valid)
        self.assertEqual(stats.valid_points, 160000)
        self.assertAlmostEqual(stats.valid_ratio, 1.0, places=6)
        self.assertLessEqual(stats.filtered_points, 50000)
        self.assertAlmostEqual(float(stats.median_camera_m[2]), 0.30, places=5)


class DepthFusionTest(unittest.TestCase):
    def test_single_frame_is_passed_through(self):
        frame = np.full((8, 8), 0.25, dtype=np.float32)
        fused = depth_fusion.fuse_depth_frames([frame])
        np.testing.assert_allclose(fused, frame)

    def test_no_frames_returns_none(self):
        self.assertIsNone(depth_fusion.fuse_depth_frames([]))

    def test_median_suppresses_a_single_dropout(self):
        frames = [np.full((8, 8), 0.25, dtype=np.float32) for _ in range(4)]
        frames[2] = np.full((8, 8), 0.60, dtype=np.float32)

        fused = depth_fusion.fuse_depth_frames(frames, min_valid_ratio=0.35, max_mad_m=0.015)

        self.assertAlmostEqual(float(np.median(fused)), 0.25, places=5)

    def test_pixels_that_disagree_over_time_are_dropped(self):
        # Every frame disagrees with the median by more than max_mad_m.
        frames = [
            np.full((8, 8), 0.20, dtype=np.float32),
            np.full((8, 8), 0.30, dtype=np.float32),
            np.full((8, 8), 0.40, dtype=np.float32),
        ]
        fused = depth_fusion.fuse_depth_frames(frames, min_valid_ratio=0.35, max_mad_m=0.001)
        self.assertEqual(float(np.count_nonzero(fused)), 0.0)

    def test_pixels_seen_by_too_few_frames_are_dropped(self):
        frames = [np.zeros((8, 8), dtype=np.float32) for _ in range(10)]
        frames[9] = np.full((8, 8), 0.25, dtype=np.float32)

        fused = depth_fusion.fuse_depth_frames(frames, min_valid_ratio=0.35, max_mad_m=0.015)

        self.assertEqual(float(np.count_nonzero(fused)), 0.0)

    def test_bilateral_smoothing_keeps_missing_pixels_missing(self):
        depth = np.full((16, 16), 0.30, dtype=np.float32)
        depth[0:4, :] = 0.0

        smoothed = depth_fusion.smooth_depth_bilateral(depth, 8.0, 5.0)

        self.assertEqual(smoothed.shape, depth.shape)
        np.testing.assert_allclose(smoothed[0:4, :], 0.0)
        self.assertAlmostEqual(float(np.median(smoothed[8:, :])), 0.30, delta=0.002)


class DepthRefineTest(unittest.TestCase):
    def test_band_keeps_pixels_near_the_median_layer(self):
        depth = np.full((120, 160), 0.30, dtype=np.float32)
        mask = blob_mask()
        depth[70:80, 50:100] = 0.60  # connected in RGB, a different depth layer

        refined = depth_refine.refine_mask_by_depth_band(mask, depth, band_m=0.018, min_valid_pixels=20)

        self.assertFalse(np.any(refined[70:80, 50:100]))
        self.assertTrue(np.any(refined[40:60, 50:100]))

    def test_band_leaves_a_small_mask_untouched(self):
        depth = np.full((120, 160), 0.30, dtype=np.float32)
        mask = np.zeros((120, 160), dtype=bool)
        mask[10:13, 10:13] = True

        refined = depth_refine.refine_mask_by_depth_band(mask, depth, band_m=0.018, min_valid_pixels=80)

        np.testing.assert_array_equal(refined, mask)

    def test_dominant_plane_removal_drops_a_flat_dominant_layer(self):
        depth = np.full((120, 160), 0.30, dtype=np.float32)
        mask = blob_mask()
        # Four fifths of the mask is one narrow depth band, i.e. the tray or
        # table, with the real surface standing proud of it.
        depth[72:80, 50:100] = 0.34

        refined = depth_refine.remove_dominant_plane(mask, depth, plane_band_m=0.006, max_plane_fraction=0.65)

        self.assertFalse(np.any(refined[40:72, 50:100]))
        self.assertTrue(np.any(refined[73:79, 50:100]))

    def test_dominant_plane_removal_refuses_to_erase_the_whole_mask(self):
        # If every pixel is on the dominant plane there is no lesion left to
        # keep, and returning an empty mask would silently delete the object.
        depth = np.full((120, 160), 0.30, dtype=np.float32)
        mask = blob_mask()

        refined = depth_refine.remove_dominant_plane(mask, depth, plane_band_m=0.006, max_plane_fraction=0.65)

        np.testing.assert_array_equal(refined, mask)

    def test_refine_all_masks_skips_kidney(self):
        depth = np.full((120, 160), 0.30, dtype=np.float32)
        masks = {"kidney": blob_mask(), "liver": blob_mask()}

        refined = depth_refine.refine_all_masks_by_depth(masks, depth)

        self.assertIs(refined["kidney"], masks["kidney"])
        self.assertEqual(set(refined), {"kidney", "liver"})


if __name__ == "__main__":
    unittest.main(verbosity=2)
