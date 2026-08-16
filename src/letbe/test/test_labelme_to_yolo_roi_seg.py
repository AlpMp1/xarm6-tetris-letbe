#!/usr/bin/env python3

import importlib.util
import pathlib
import tempfile
import unittest

import cv2
import numpy as np


MODULE_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "tools"
    / "labelme_to_yolo_roi_seg.py"
)
SPEC = importlib.util.spec_from_file_location("labelme_to_yolo_roi_seg", MODULE_PATH)
converter = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(converter)


class LabelmeToYoloRoiSegTest(unittest.TestCase):
    def test_expanded_crop_box_is_clamped_to_image_bounds(self):
        points = [[2, 3], [12, 3], [12, 10], [2, 10]]

        box = converter.expanded_crop_box(points, image_width=30, image_height=20, padding_px=5)

        self.assertEqual(converter.CropBox(left=0, top=0, right=17, bottom=15), box)
        self.assertEqual(17, box.width)
        self.assertEqual(15, box.height)

    def test_shape_to_roi_yolo_line_shifts_and_normalizes_polygon(self):
        shape = {
            "label": "RED",
            "shape_type": "polygon",
            "points": [[10, 20], [30, 20], [30, 50], [10, 50]],
        }
        box = converter.CropBox(left=0, top=10, right=40, bottom=60)

        line = converter.shape_to_roi_yolo_line(shape, box)

        self.assertEqual(
            "0 0.250000 0.200000 0.750000 0.200000 0.750000 0.800000 0.250000 0.800000",
            line,
        )

    def test_convert_dataset_writes_one_roi_image_and_label_per_shape(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            root = pathlib.Path(temp_dir)
            src = root / "src"
            out = root / "out"
            src.mkdir()
            image_path = src / "sample_001.png"
            image = np.full((80, 100, 3), 255, dtype=np.uint8)
            cv2.rectangle(image, (10, 20), (30, 50), (0, 0, 255), -1)
            cv2.rectangle(image, (60, 15), (80, 45), (255, 0, 0), -1)
            self.assertTrue(cv2.imwrite(str(image_path), image))
            (src / "sample_001.json").write_text(
                """
{
  "version": "5.4.1",
  "shapes": [
    {
      "label": "RED",
      "points": [[10, 20], [30, 20], [30, 50], [10, 50]],
      "group_id": null,
      "description": "",
      "shape_type": "polygon",
      "flags": {},
      "mask": null
    },
    {
      "label": "BLUE",
      "points": [[60, 15], [80, 15], [80, 45], [60, 45]],
      "group_id": null,
      "description": "",
      "shape_type": "polygon",
      "flags": {},
      "mask": null
    }
  ],
  "imagePath": "sample_001.png",
  "imageData": null,
  "imageHeight": 80,
  "imageWidth": 100
}
""",
                encoding="utf-8",
            )

            report = converter.convert_dataset(
                src,
                out,
                padding_px=10,
                val_ratio=0.5,
                overwrite=True,
            )

            self.assertEqual(1, report.train_count)
            self.assertEqual(1, report.val_count)
            self.assertEqual(2, report.label_count)
            self.assertTrue((out / "images" / "train" / "sample_001_s001_RED.png").exists())
            self.assertTrue((out / "labels" / "train" / "sample_001_s001_RED.txt").exists())
            self.assertTrue((out / "images" / "val" / "sample_001_s002_BLUE.png").exists())
            self.assertTrue((out / "labels" / "val" / "sample_001_s002_BLUE.txt").exists())
            self.assertIn("0: TOP_FACE", (out / "data.yaml").read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
