#!/usr/bin/env python3
"""Unit tests for mis_perception.yolo_segmenter and mis_perception.stl_constraints.

Neither module is imported for its heavy dependency here: the YOLO geometry is
exercised through its pure helpers, and ultralytics is absent by design from the
interpreter the ROS node runs on.

Run with:  /usr/bin/python3 test/test_yolo_and_stl.py
"""

import os
import struct
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from mis_perception import stl_constraints, yolo_segmenter  # noqa: E402
from mis_perception.intrinsics import Intrinsics  # noqa: E402

INTR = Intrinsics(fx=600.0, fy=600.0, cx=320.0, cy=240.0)
SHAPE = (480, 640)


def write_binary_stl(vertices: np.ndarray, path: str) -> None:
    """Two triangles per face; vertices give the faces in groups of 3."""
    triangles = vertices.reshape(-1, 3, 3)
    with open(path, "wb") as handle:
        handle.write(b"\0" * 80)
        handle.write(struct.pack("<I", len(triangles)))
        for triangle in triangles:
            handle.write(struct.pack("<fff", 0.0, 0.0, 1.0))
            for vertex in triangle:
                handle.write(struct.pack("<fff", *(float(v) for v in vertex)))
            handle.write(struct.pack("<H", 0))


def square_stl_mm(half_mm: float = 50.0) -> np.ndarray:
    lo, hi = -half_mm, half_mm
    quad = [
        (lo, lo, 0.0), (hi, lo, 0.0), (hi, hi, 0.0),
        (lo, lo, 0.0), (hi, hi, 0.0), (lo, hi, 0.0),
    ]
    return np.array(quad, dtype=np.float32)


def make_frame(bgr: tuple[int, int, int]) -> np.ndarray:
    frame = np.zeros((*SHAPE, 3), dtype=np.uint8)
    frame[:, :] = bgr
    return frame


class LoadStlTest(unittest.TestCase):
    def test_binary_stl_round_trips(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "square.stl")
            write_binary_stl(square_stl_mm(50.0), path)

            vertices = stl_constraints.load_stl_vertices(path)

        self.assertEqual(vertices.shape, (6, 3))
        np.testing.assert_allclose(vertices.max(axis=0), [50.0, 50.0, 0.0], atol=1e-5)
        np.testing.assert_allclose(vertices.min(axis=0), [-50.0, -50.0, 0.0], atol=1e-5)

    def test_ascii_stl_is_parsed(self):
        text = """solid test
facet normal 0 0 1
  outer loop
    vertex -50 -50 0
    vertex 50 -50 0
    vertex 50 50 0
  endloop
endfacet
endsolid test
"""
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "square_ascii.stl")
            with open(path, "w", encoding="utf-8") as handle:
                handle.write(text)

            vertices = stl_constraints.load_stl_vertices(path)

        self.assertEqual(vertices.shape, (3, 3))
        np.testing.assert_allclose(vertices[1], [50.0, -50.0, 0.0], atol=1e-6)


class StlProjectedMaskTest(unittest.TestCase):
    def test_square_projects_onto_the_expected_pixels(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "square.stl")
            write_binary_stl(square_stl_mm(50.0), path)
            # STL sits 0.5 m in front of the camera, already in camera axes.
            t_camera_stl = np.eye(4)
            t_camera_stl[2, 3] = 0.5

            mask = stl_constraints.stl_projected_mask(path, INTR, t_camera_stl, SHAPE)

        # +/-50 mm at 0.5 m through fx=600 => +/-60 px around the principal point.
        self.assertTrue(mask[240, 320])
        self.assertTrue(mask[240, 262])
        self.assertTrue(mask[182, 320])
        self.assertFalse(mask[240, 400])
        self.assertFalse(mask[100, 320])

    def test_a_pose_placing_the_stl_behind_the_camera_yields_an_empty_mask(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "square.stl")
            write_binary_stl(square_stl_mm(50.0), path)
            t_camera_stl = np.eye(4)
            t_camera_stl[2, 3] = -0.5  # behind the camera

            mask = stl_constraints.stl_projected_mask(path, INTR, t_camera_stl, SHAPE)

        self.assertFalse(np.any(mask))


class ApplyStlConstraintTest(unittest.TestCase):
    def test_missing_prior_is_a_no_op(self):
        mask = np.zeros(SHAPE, dtype=bool)
        mask[100:200, 100:200] = True
        np.testing.assert_array_equal(stl_constraints.apply_stl_constraint(mask, None), mask)

    def test_empty_prior_is_a_no_op(self):
        mask = np.zeros(SHAPE, dtype=bool)
        mask[100:200, 100:200] = True
        empty = np.zeros(SHAPE, dtype=bool)
        np.testing.assert_array_equal(stl_constraints.apply_stl_constraint(mask, empty), mask)

    def test_prior_intersects_the_mask(self):
        mask = np.zeros(SHAPE, dtype=bool)
        mask[100:200, 100:200] = True
        prior = np.zeros(SHAPE, dtype=bool)
        prior[150:300, 150:300] = True

        combined = stl_constraints.apply_stl_constraint(mask, prior)

        self.assertTrue(combined[160, 160])
        self.assertFalse(combined[110, 110])  # in mask, outside prior
        self.assertFalse(combined[250, 250])  # in prior, outside mask


class BoxesToClassMasksTest(unittest.TestCase):
    def test_boxes_of_one_class_are_unioned(self):
        boxes = [
            ("liver", 0.9, (10, 20, 40, 60)),
            ("liver", 0.7, (100, 100, 140, 150)),
        ]

        masks = yolo_segmenter.boxes_to_class_masks(boxes, SHAPE)

        self.assertEqual(set(masks), {"liver"})
        self.assertTrue(masks["liver"][30, 20])
        self.assertTrue(masks["liver"][120, 120])
        self.assertFalse(masks["liver"][200, 200])

    def test_boxes_are_clipped_to_the_image(self):
        boxes = [("liver", 0.9, (-50, -50, 700, 700))]

        masks = yolo_segmenter.boxes_to_class_masks(boxes, SHAPE)

        self.assertTrue(masks["liver"].all())

    def test_degenerate_boxes_are_dropped(self):
        boxes = [("liver", 0.9, (100, 100, 100, 150))]

        masks = yolo_segmenter.boxes_to_class_masks(boxes, SHAPE)

        self.assertEqual(masks, {})

    def test_best_lesion_box_prefers_confidence_and_ignores_other_classes(self):
        boxes = [
            ("liver", 0.99, (0, 0, 10, 10)),
            ("lesion", 0.55, (10, 10, 60, 60)),
            ("lesion", 0.80, (20, 20, 70, 70)),
        ]

        best = yolo_segmenter.best_lesion_box(boxes)

        self.assertIsNotNone(best)
        self.assertAlmostEqual(best[0], 0.80, places=6)
        self.assertEqual(best[1], (20, 20, 70, 70))

    def test_best_lesion_box_is_none_without_a_lesion(self):
        self.assertIsNone(yolo_segmenter.best_lesion_box([("liver", 0.9, (0, 0, 10, 10))]))


class LesionCircleTest(unittest.TestCase):
    def test_uniform_frame_yields_no_circle(self):
        # Nothing red, so no candidate centre survives the colour gate.
        self.assertIsNone(yolo_segmenter.lesion_circle(make_frame((0, 120, 0)), (100, 100, 400, 380)))

    def test_a_small_box_is_rejected_before_any_search(self):
        self.assertIsNone(yolo_segmenter.lesion_circle(make_frame((0, 0, 90)), (10, 10, 25, 25)))

    def test_a_concentric_dome_is_located(self):
        # Dark red everywhere (passes the red gate: hue 0, sat 255, val 90), with
        # concentric brighter rings forming the dome the search should centre on.
        frame = np.zeros((*SHAPE, 3), dtype=np.uint8)
        yy, xx = np.indices(SHAPE)
        radius = np.sqrt((xx - 320.0) ** 2 + (yy - 240.0) ** 2)
        frame[radius > 62] = (0, 0, 88)
        frame[(radius <= 62) & (radius > 40)] = (0, 0, 96)
        frame[(radius <= 40) & (radius > 20)] = (0, 0, 112)
        frame[radius <= 20] = (0, 0, 130)

        circle = yolo_segmenter.lesion_circle(frame, (240, 160, 400, 320))

        self.assertIsNotNone(circle)
        cx, cy, found_radius = circle
        self.assertLess(abs(cx - 320), 12)
        self.assertLess(abs(cy - 240), 12)
        self.assertGreater(found_radius, 0)

    def test_refine_falls_back_to_the_box_when_no_circle_is_found(self):
        frame = make_frame((0, 120, 0))
        box = (100, 100, 400, 380)
        masks = yolo_segmenter.boxes_to_class_masks([("lesion", 0.9, box)], SHAPE)

        refined = yolo_segmenter.refine_lesion_mask(frame, masks["lesion"], box)

        np.testing.assert_array_equal(refined, masks["lesion"])

    def test_refine_keeps_the_disk_inside_the_box(self):
        frame = np.zeros((*SHAPE, 3), dtype=np.uint8)
        yy, xx = np.indices(SHAPE)
        radius = np.sqrt((xx - 320.0) ** 2 + (yy - 240.0) ** 2)
        frame[radius > 62] = (0, 0, 88)
        frame[(radius <= 62) & (radius > 40)] = (0, 0, 96)
        frame[(radius <= 40) & (radius > 20)] = (0, 0, 112)
        frame[radius <= 20] = (0, 0, 130)
        box = (240, 160, 400, 320)

        masks = yolo_segmenter.boxes_to_class_masks([("lesion", 0.9, box)], SHAPE)
        refined = yolo_segmenter.refine_lesion_mask(frame, masks["lesion"], box)

        outside = refined.copy()
        outside[box[1] : box[3] + 1, box[0] : box[2] + 1] = False
        self.assertFalse(np.any(outside))
        self.assertTrue(refined[240, 320])


class LazyImportTest(unittest.TestCase):
    def test_importing_the_module_does_not_require_ultralytics(self):
        # The module is imported at the top of this file; reaching here means the
        # node can start without the optional dependency.
        self.assertTrue(hasattr(yolo_segmenter, "YoloSegmenter"))

    def test_load_yolo_explains_the_missing_dependency(self):
        try:
            import ultralytics  # noqa: F401
        except ImportError:
            pass
        else:
            self.skipTest("ultralytics is installed here; the error path cannot be exercised")

        with self.assertRaises(RuntimeError) as caught:
            yolo_segmenter.load_yolo("models/best.pt", "cpu")

        self.assertIn("ultralytics", str(caught.exception))
        self.assertIn("segmenter_backend:=material", str(caught.exception))


if __name__ == "__main__":
    unittest.main(verbosity=2)
