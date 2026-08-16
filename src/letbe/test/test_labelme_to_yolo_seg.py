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
    / "labelme_to_yolo_seg.py"
)
SPEC = importlib.util.spec_from_file_location("labelme_to_yolo_seg", MODULE_PATH)
converter = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(converter)


class LabelmeToYoloSegTest(unittest.TestCase):
    def test_converts_polygon_points_to_normalized_yolo_line(self):
        shape = {
            "label": "RED",
            "shape_type": "polygon",
            "points": [[10, 20], [30, 20], [30, 50], [10, 50]],
        }

        line = converter.shape_to_yolo_line(shape, image_width=100, image_height=200)

        self.assertEqual(
            "0 0.100000 0.100000 0.300000 0.100000 0.300000 0.250000 0.100000 0.250000",
            line,
        )

    def test_can_convert_any_piece_color_to_single_top_face_class(self):
        shape = {
            "label": "PURPLE",
            "shape_type": "polygon",
            "points": [[10, 20], [30, 20], [30, 50], [10, 50]],
        }

        line = converter.shape_to_yolo_line(
            shape,
            image_width=100,
            image_height=200,
            class_mode="single_top_face",
        )

        self.assertEqual(
            "0 0.100000 0.100000 0.300000 0.100000 0.300000 0.250000 0.100000 0.250000",
            line,
        )

    def test_rejects_unknown_labels_and_short_polygons(self):
        bad_label = {"label": "WHITE", "shape_type": "polygon", "points": [[0, 0]] * 4}
        short_polygon = {
            "label": "RED",
            "shape_type": "polygon",
            "points": [[0, 0], [1, 0], [1, 1]],
        }

        with self.assertRaises(ValueError):
            converter.shape_to_yolo_line(bad_label, 100, 100)
        with self.assertRaises(ValueError):
            converter.shape_to_yolo_line(short_polygon, 100, 100)

    def test_builds_train_val_dataset_from_labelme_files(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            root = pathlib.Path(temp_dir)
            src = root / "src"
            out = root / "out"
            src.mkdir()
            for index in range(1, 4):
                image_path = src / f"sample_{index:03d}.png"
                image = np.full((20, 40, 3), 255, dtype=np.uint8)
                self.assertTrue(cv2.imwrite(str(image_path), image))
                json_path = src / f"sample_{index:03d}.json"
                json_path.write_text(
                    """
{
  "version": "5.4.1",
  "shapes": [
    {
      "label": "BLUE",
      "points": [[4, 2], [12, 2], [12, 8], [4, 8]],
      "group_id": null,
      "description": "",
      "shape_type": "polygon",
      "flags": {},
      "mask": null
    }
  ],
  "imagePath": "sample_%03d.png",
  "imageData": null,
  "imageHeight": 20,
  "imageWidth": 40
}
"""
                    % index,
                    encoding="utf-8",
                )

            report = converter.convert_dataset(src, out, val_count=1, overwrite=True)

            self.assertEqual(2, report.train_count)
            self.assertEqual(1, report.val_count)
            self.assertTrue((out / "images" / "train" / "sample_001.png").exists())
            self.assertTrue((out / "labels" / "train" / "sample_001.txt").exists())
            self.assertTrue((out / "images" / "val" / "sample_003.png").exists())
            self.assertIn("names:", (out / "data.yaml").read_text(encoding="utf-8"))

    def test_single_top_face_dataset_writes_one_class_yaml(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            root = pathlib.Path(temp_dir)
            src = root / "src"
            out = root / "out"
            src.mkdir()
            image_path = src / "sample_001.png"
            image = np.full((20, 40, 3), 255, dtype=np.uint8)
            self.assertTrue(cv2.imwrite(str(image_path), image))
            (src / "sample_001.json").write_text(
                """
{
  "version": "5.4.1",
  "shapes": [
    {
      "label": "BLUE",
      "points": [[4, 2], [12, 2], [12, 8], [4, 8]],
      "group_id": null,
      "description": "",
      "shape_type": "polygon",
      "flags": {},
      "mask": null
    },
    {
      "label": "BROWN",
      "points": [[14, 2], [22, 2], [22, 8], [14, 8]],
      "group_id": null,
      "description": "",
      "shape_type": "polygon",
      "flags": {},
      "mask": null
    }
  ],
  "imagePath": "sample_001.png",
  "imageData": null,
  "imageHeight": 20,
  "imageWidth": 40
}
""",
                encoding="utf-8",
            )

            report = converter.convert_dataset(
                src,
                out,
                val_count=0,
                overwrite=True,
                class_mode="single_top_face",
            )

            self.assertEqual(2, report.label_count)
            self.assertEqual(
                ["0 0.100000 0.100000 0.300000 0.100000 0.300000 0.400000 0.100000 0.400000",
                 "0 0.350000 0.100000 0.550000 0.100000 0.550000 0.400000 0.350000 0.400000"],
                (out / "labels" / "train" / "sample_001.txt").read_text(encoding="utf-8").splitlines(),
            )
            self.assertIn("0: TOP_FACE", (out / "data.yaml").read_text(encoding="utf-8"))
            self.assertNotIn("1:", (out / "data.yaml").read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
