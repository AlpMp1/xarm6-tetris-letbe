#!/usr/bin/env python3

import importlib.util
import pathlib
import unittest

import numpy as np


MODULE_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "tools"
    / "eval_opencv_roi_yolo_topface.py"
)
SPEC = importlib.util.spec_from_file_location("eval_opencv_roi_yolo_topface", MODULE_PATH)
evaluator = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(evaluator)


class EvalOpenCvRoiYoloTopfaceTest(unittest.TestCase):
    def test_expanded_bbox_clips_to_image_bounds(self):
        bbox = evaluator.expand_bbox((2, 3, 10, 12), margin_px=8, image_shape=(20, 25))

        self.assertEqual((0, 0, 20, 20), bbox)

    def test_place_roi_mask_maps_crop_pixels_back_to_full_image(self):
        roi_mask = np.zeros((4, 5), dtype=np.uint8)
        roi_mask[1:3, 2:5] = 255

        full = evaluator.place_roi_mask(roi_mask, bbox=(10, 20, 5, 4), image_shape=(40, 50))

        self.assertEqual((40, 50), full.shape)
        self.assertEqual(255, int(full[21, 12]))
        self.assertEqual(255, int(full[22, 14]))
        self.assertEqual(0, int(full[20, 10]))

    def test_find_coarse_candidates_filters_by_min_area_rect_area(self):
        mask = np.zeros((80, 100), dtype=np.uint8)
        mask[5:8, 5:8] = 255
        mask[20:40, 30:60] = 255
        mask[50:78, 1:98] = 255

        candidates = evaluator.find_coarse_candidates(
            mask,
            min_rect_area=400,
            max_rect_area=2000,
        )

        self.assertEqual(1, len(candidates))
        self.assertEqual((30, 20, 30, 20), candidates[0].bbox)


if __name__ == "__main__":
    unittest.main()
