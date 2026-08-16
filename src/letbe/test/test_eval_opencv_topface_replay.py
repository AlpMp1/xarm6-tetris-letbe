#!/usr/bin/env python3

import importlib.util
import pathlib
import unittest

import cv2
import numpy as np


MODULE_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "tools"
    / "eval_opencv_topface_replay.py"
)
SPEC = importlib.util.spec_from_file_location("eval_opencv_topface_replay", MODULE_PATH)
evaluator = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(evaluator)


class EvalOpenCvTopfaceReplayTest(unittest.TestCase):
    def test_polygon_mask_fills_labelme_points(self):
        mask = evaluator.polygon_mask(
            image_shape=(20, 30),
            points=[[5, 5], [15, 5], [15, 15], [5, 15]],
        )

        self.assertEqual(np.uint8, mask.dtype)
        self.assertEqual((20, 30), mask.shape)
        self.assertGreater(cv2.countNonZero(mask), 90)
        self.assertEqual(255, int(mask[10, 10]))

    def test_extract_components_filters_small_noise(self):
        mask = np.zeros((30, 40), dtype=np.uint8)
        mask[2:4, 2:4] = 255
        mask[10:20, 10:22] = 255

        components = evaluator.extract_components(mask, min_area_px=20)

        self.assertEqual(1, len(components))
        self.assertEqual(120, components[0].area_px)

    def test_greedy_match_reports_matched_and_missed_gt(self):
        gt_a = np.zeros((20, 20), dtype=np.uint8)
        gt_b = np.zeros((20, 20), dtype=np.uint8)
        pred = np.zeros((20, 20), dtype=np.uint8)
        gt_a[2:10, 2:10] = 255
        gt_b[12:18, 12:18] = 255
        pred[2:10, 2:10] = 255
        components = evaluator.extract_components(pred, min_area_px=1)

        matches = evaluator.match_gt_to_components([gt_a, gt_b], components)

        self.assertEqual(2, len(matches))
        self.assertTrue(matches[0].matched)
        self.assertAlmostEqual(1.0, matches[0].iou)
        self.assertFalse(matches[1].matched)
        self.assertEqual(0.0, matches[1].iou)


if __name__ == "__main__":
    unittest.main()
