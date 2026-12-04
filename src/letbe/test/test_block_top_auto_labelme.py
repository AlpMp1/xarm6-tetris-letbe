#!/usr/bin/env python3

import importlib.util
import json
import pathlib
import tempfile
import unittest

import cv2
import numpy as np


MODULE_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "tools"
    / "block_top_auto_labelme.py"
)
SPEC = importlib.util.spec_from_file_location("block_top_auto_labelme", MODULE_PATH)
auto_labelme = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(auto_labelme)


class BlockTopAutoLabelmeTest(unittest.TestCase):
    def test_detects_colored_top_faces_as_labelme_shapes(self):
        image = np.full((240, 320, 3), 245, dtype=np.uint8)
        cv2.rectangle(image, (30, 40), (90, 100), (0, 0, 220), -1)
        cv2.rectangle(image, (140, 70), (210, 130), (210, 40, 30), -1)

        shapes = auto_labelme.detect_top_face_shapes(
            image,
            min_area=1000,
            simplify_epsilon_ratio=0.02,
        )

        labels = sorted(shape["label"] for shape in shapes)
        self.assertEqual(["BLUE", "RED"], labels)
        for shape in shapes:
            self.assertEqual("polygon", shape["shape_type"])
            self.assertGreaterEqual(len(shape["points"]), 4)
            for x, y in shape["points"]:
                self.assertGreaterEqual(x, 0)
                self.assertLessEqual(x, 320)
                self.assertGreaterEqual(y, 0)
                self.assertLessEqual(y, 240)

    def test_writes_labelme_json_next_to_image_without_embedding_image_data(self):
        image = np.full((120, 160, 3), 245, dtype=np.uint8)
        cv2.rectangle(image, (20, 30), (70, 80), (0, 220, 220), -1)

        with tempfile.TemporaryDirectory() as temp_dir:
            image_path = pathlib.Path(temp_dir) / "sample.png"
            self.assertTrue(cv2.imwrite(str(image_path), image))

            output_path = auto_labelme.annotate_image(
                image_path,
                overwrite=True,
                min_area=500,
            )

            self.assertEqual(image_path.with_suffix(".json"), output_path)
            data = json.loads(output_path.read_text(encoding="utf-8"))
            self.assertEqual("5.4.1", data["version"])
            self.assertEqual("sample.png", data["imagePath"])
            self.assertIsNone(data["imageData"])
            self.assertEqual(160, data["imageWidth"])
            self.assertEqual(120, data["imageHeight"])
            self.assertEqual(["YELLOW"], [shape["label"] for shape in data["shapes"]])

    def test_ignores_large_low_saturation_tray_region(self):
        image = np.full((240, 320, 3), 245, dtype=np.uint8)
        cv2.rectangle(image, (90, 30), (230, 210), (130, 150, 130), -1)

        shapes = auto_labelme.detect_top_face_shapes(image, min_area=500)

        self.assertEqual([], shapes)

    def test_keeps_largest_five_shapes_per_color_by_default(self):
        image = np.full((260, 360, 3), 245, dtype=np.uint8)
        sizes = [20, 24, 28, 32, 36, 40]
        for index, size in enumerate(sizes):
            x = 20 + index * 55
            cv2.rectangle(image, (x, 40), (x + size, 40 + size), (0, 0, 220), -1)

        shapes = auto_labelme.detect_top_face_shapes(image, min_area=100)

        self.assertEqual(5, len(shapes))
        areas = sorted(auto_labelme.shape_area(shape) for shape in shapes)
        self.assertGreater(areas[0], 20 * 20)


if __name__ == "__main__":
    unittest.main()
