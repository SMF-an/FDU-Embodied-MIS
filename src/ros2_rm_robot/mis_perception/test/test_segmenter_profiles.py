#!/usr/bin/env python3
"""Contract tests for the ported segmenter. No ROS, no hardware.

These do not assert that any profile segments correctly: the colour thresholds
are tuned for one phantom under one light, and asserting on synthetic colours
would only pin down the tunings, not their correctness. What is checked here is
the interface the node depends on and the behaviour of the morphological
helpers, both of which must hold whatever the thresholds become.

Run with:  /usr/bin/python3 test/test_segmenter_profiles.py
"""

import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from mis_perception import segmenter as seg  # noqa: E402

MATERIAL_PROFILES = (
    "legacy",
    "painted",
    "endoscope",
    "endoscope-bright",
    "endoscope-dark",
    "endoscope-deep",
)

# The node publishes exactly these; a profile that stops emitting one of them
# silently drops a class from the scene.
CLASS_NAMES = ("liver", "kidney", "gallbladder", "bowel", "omentum", "vessel", "lesion")


def blank(shape=(120, 160)) -> np.ndarray:
    return np.zeros((*shape, 3), dtype=np.uint8)


class MaterialProfileTest(unittest.TestCase):
    def test_every_profile_constructs(self):
        for profile in MATERIAL_PROFILES:
            with self.subTest(profile=profile):
                self.assertEqual(seg.PhantomMaterialSegmenter(profile=profile).profile, profile)

    def test_unknown_profile_is_rejected(self):
        with self.assertRaises(ValueError):
            seg.PhantomMaterialSegmenter(profile="endoscope-ultra")

    def test_every_profile_returns_bool_masks_for_known_classes_only(self):
        color = blank()
        for profile in MATERIAL_PROFILES:
            with self.subTest(profile=profile):
                masks = seg.PhantomMaterialSegmenter(profile=profile).predict_all(color)
                # A profile may omit a class (the node treats a missing key as
                # "not detected"), but it must never invent a name the node does
                # not publish, or that mask would be silently discarded.
                self.assertLessEqual(set(masks), set(CLASS_NAMES))
                for name, raw in masks.items():
                    mask = np.asarray(raw)
                    self.assertEqual(mask.dtype, np.bool_, name)
                    self.assertEqual(mask.shape, color.shape[:2], name)

    def test_the_profiles_agree_on_the_core_classes(self):
        color = blank()
        core = {"liver", "kidney", "gallbladder", "bowel", "vessel", "lesion"}
        for profile in MATERIAL_PROFILES:
            with self.subTest(profile=profile):
                masks = seg.PhantomMaterialSegmenter(profile=profile).predict_all(color)
                self.assertLessEqual(core, set(masks))

    def test_legacy_omits_omentum(self):
        # Recorded deliberately: the legacy profile has no omentum rule at all,
        # so the node reports that class as undetected rather than empty-by-
        # accident. If a rule is added later, this test should be updated.
        masks = seg.PhantomMaterialSegmenter(profile="legacy").predict_all(blank())
        self.assertNotIn("omentum", masks)

    def test_profiles_tolerate_a_greyscale_sized_image(self):
        # No colour at all: every mask should come back empty rather than raise.
        for profile in MATERIAL_PROFILES:
            with self.subTest(profile=profile):
                masks = seg.PhantomMaterialSegmenter(profile=profile).predict_all(blank((64, 64)))
                for mask in masks.values():
                    self.assertFalse(np.any(mask))


class FillEnclosedTest(unittest.TestCase):
    def test_an_enclosed_hole_is_filled(self):
        ring = np.zeros((80, 80), dtype=bool)
        ring[10:70, 10:70] = True
        ring[30:50, 30:50] = False

        filled = seg.PhantomMaterialSegmenter._fill_enclosed(ring)

        self.assertTrue(filled[40, 40])

    def test_a_hole_touching_the_border_is_not_filled(self):
        # An open notch is part of the shape, not a hole in it, so filling it
        # would invent area that was never segmented.
        shape = np.zeros((80, 80), dtype=bool)
        shape[10:70, 10:70] = True
        shape[10:30, 30:50] = False  # reaches the top edge of the blob

        filled = seg.PhantomMaterialSegmenter._fill_enclosed(shape)

        self.assertFalse(filled[20, 40])

    def test_an_empty_mask_stays_empty(self):
        filled = seg.PhantomMaterialSegmenter._fill_enclosed(np.zeros((40, 40), dtype=bool))
        self.assertFalse(np.any(filled))


class SmoothMaskTest(unittest.TestCase):
    def test_output_is_a_bool_mask_of_the_same_shape(self):
        mask = np.zeros((80, 80), dtype=bool)
        mask[30:50, 30:50] = True

        smoothed = seg.PhantomMaterialSegmenter._smooth_mask(mask, close_size=9, blur=5)

        self.assertEqual(smoothed.dtype, np.bool_)
        self.assertEqual(smoothed.shape, mask.shape)

    def test_speckle_is_removed_but_the_body_survives(self):
        mask = np.zeros((80, 80), dtype=bool)
        mask[30:50, 30:50] = True
        mask[5:7, 5:7] = True  # an isolated two-pixel dot

        smoothed = seg.PhantomMaterialSegmenter._smooth_mask(mask, close_size=9, blur=5)

        self.assertTrue(np.any(smoothed[35:45, 35:45]))
        self.assertFalse(np.any(smoothed[0:10, 0:10]))

    def test_an_empty_mask_stays_empty(self):
        smoothed = seg.PhantomMaterialSegmenter._smooth_mask(np.zeros((40, 40), dtype=bool), 7, 5)
        self.assertFalse(np.any(smoothed))


class DropElongatedTest(unittest.TestCase):
    def test_a_square_survives(self):
        mask = np.zeros((100, 100), dtype=bool)
        mask[20:80, 20:80] = True

        kept = seg.PhantomMaterialSegmenter._drop_elongated(mask, max_aspect=4.5)

        self.assertTrue(kept[50, 50])

    def test_a_long_thin_streak_is_dropped(self):
        mask = np.zeros((100, 100), dtype=bool)
        mask[48:52, 5:95] = True  # 90x4, an aspect ratio of 22

        kept = seg.PhantomMaterialSegmenter._drop_elongated(mask, max_aspect=4.5)

        self.assertFalse(np.any(kept))

    def test_an_empty_mask_stays_empty(self):
        kept = seg.PhantomMaterialSegmenter._drop_elongated(np.zeros((40, 40), dtype=bool), 4.5)
        self.assertFalse(np.any(kept))


class LesionSegmenterTest(unittest.TestCase):
    def test_named_profiles_construct_and_return_masks(self):
        for profile in ("painted", "official", "pink", "pink-real", "auto"):
            with self.subTest(profile=profile):
                masks = seg.PhantomLesionSegmenter(profile).predict(blank())
                self.assertIsInstance(masks, list)
                for mask in masks:
                    self.assertEqual(np.asarray(mask).dtype, np.bool_)
                    self.assertEqual(np.asarray(mask).shape, (120, 160))


if __name__ == "__main__":
    unittest.main(verbosity=2)
