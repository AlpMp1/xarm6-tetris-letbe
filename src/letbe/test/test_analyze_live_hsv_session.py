#!/usr/bin/env python3

import csv
import importlib.util
import os
import pathlib
import shutil
import tempfile
import unittest

import cv2
import numpy as np


MODULE_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "tools"
    / "analyze_live_hsv_session.py"
)
SPEC = importlib.util.spec_from_file_location("analyze_live_hsv_session", MODULE_PATH)
tuning = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(tuning)


class AnalyzeLiveHsvSessionTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = pathlib.Path(self.temp.name)
        self.session_root = self.root / "session"
        self.replay_root = self.root / "replay"

    def tearDown(self):
        self.temp.cleanup()

    def _write_frame(self, round_index, frame_index, token, size=(1280, 720)):
        path = (
            self.session_root
            / "round_{:02d}".format(round_index)
            / "frame_{:02d}".format(frame_index)
            / "01_raw_rectified.png"
        )
        path.parent.mkdir(parents=True, exist_ok=True)
        image = np.zeros((size[1], size[0], 3), dtype=np.uint8)
        image[0, 0] = (token % 251, (token * 3) % 251, (token * 7) % 251)
        self.assertTrue(cv2.imwrite(str(path), image))
        timestamp_ns = 1700000000000000000 + token * 1000000
        os.utime(str(path), ns=(timestamp_ns, timestamp_ns))
        return path

    def _create_captures(self):
        token = 1
        paths = []
        for round_index in range(1, 4):
            for frame_index in range(1, 6):
                paths.append(
                    self._write_frame(round_index, frame_index, token)
                )
                token += 1
        return paths

    @staticmethod
    def _diagnostic_fields():
        return [
            "index",
            "color",
            "attempted",
            "success",
            "failure_code",
            "refined_status",
            "refined_updown",
            "coarse_center_x",
            "coarse_center_y",
            "refined_center_x",
            "refined_center_y",
            "refined_short_side_px",
            "pick_x",
            "pick_y",
            "pick_edge_distance_px",
            "pick_edge_distance_short_side_ratio",
        ]

    def _diagnostic_rows(self, zero_edge=False):
        colors = ["ORANGE", "YELLOW", "PURPLE", "GREEN", "BLUE", "BROWN", "RED"]
        rows = []
        for index in range(35):
            x = 30.0 + (index % 5) * 40.0
            y = 30.0 + (index // 5) * 40.0
            edge_px = 0.0 if zero_edge and index == 0 else 5.0
            edge_ratio = 0.0 if zero_edge and index == 0 else 0.25
            rows.append({
                "index": str(index + 1),
                "color": colors[index // 5],
                "attempted": "true",
                "success": "true",
                "failure_code": "NONE",
                "refined_status": str(30 + index),
                "refined_updown": "false",
                "coarse_center_x": str(x),
                "coarse_center_y": str(y),
                "refined_center_x": str(x),
                "refined_center_y": str(y),
                "refined_short_side_px": "20",
                "pick_x": str(x),
                "pick_y": str(y),
                "pick_edge_distance_px": str(edge_px),
                "pick_edge_distance_short_side_ratio": str(edge_ratio),
            })
        return rows

    def _create_replay(self, captures, failed_first_frame=False, zero_edge=False):
        self.replay_root.mkdir(parents=True, exist_ok=True)
        summary_fields = [
            "input_path",
            "total_targets",
            "refinement_attempted",
            "refinement_succeeded",
            "refinement_failed",
            "execution_ready",
            "block_reason",
            "output_directory",
        ]
        summary_rows = []
        for index, input_path in enumerate(captures):
            output_directory = self.replay_root / "frame_{:02d}".format(index + 1)
            output_directory.mkdir(parents=True, exist_ok=True)
            with (output_directory / "top_face_diagnostics.csv").open(
                "w", newline="", encoding="utf-8"
            ) as stream:
                writer = csv.DictWriter(stream, fieldnames=self._diagnostic_fields())
                writer.writeheader()
                writer.writerows(self._diagnostic_rows(zero_edge=zero_edge))
            failed = failed_first_frame and index == 0
            summary_rows.append({
                "input_path": str(input_path.resolve()),
                "total_targets": "35",
                "refinement_attempted": "35",
                "refinement_succeeded": "34" if failed else "35",
                "refinement_failed": "1" if failed else "0",
                "execution_ready": "false" if failed else "true",
                "block_reason": "TOP_FACE_REFINEMENT_FAILED" if failed else "",
                "output_directory": str(output_directory.resolve()),
            })
        with (self.replay_root / "replay_summary.csv").open(
            "w", newline="", encoding="utf-8"
        ) as stream:
            writer = csv.DictWriter(stream, fieldnames=summary_fields)
            writer.writeheader()
            writer.writerows(summary_rows)

    def test_validate_captures_accepts_three_complete_distinct_rounds(self):
        self._create_captures()

        report = tuning.validate_captures(self.session_root)

        self.assertEqual(15, report.frame_count)
        self.assertEqual((1280, 720), report.image_size)
        self.assertEqual([], report.errors)

    def test_validate_captures_accepts_completed_round_prefix(self):
        for frame_index in range(1, 6):
            self._write_frame(1, frame_index, frame_index)

        report = tuning.validate_captures(self.session_root, completed_rounds=1)

        self.assertEqual(5, report.frame_count)
        self.assertEqual([], report.errors)

    def test_validate_captures_rejects_duplicate_frame_in_same_round(self):
        paths = self._create_captures()
        shutil.copyfile(str(paths[0]), str(paths[1]))

        report = tuning.validate_captures(self.session_root)

        self.assertIn("duplicate image content", "\n".join(report.errors))

    def test_validate_captures_rejects_wrong_count_or_resolution(self):
        paths = self._create_captures()
        paths[4].unlink()
        self._write_frame(2, 5, 99, size=(640, 480))

        report = tuning.validate_captures(self.session_root)

        failures = "\n".join(report.errors)
        self.assertIn("expected 5 frames", failures)
        self.assertIn("capture resolutions differ", failures)

    def test_match_uses_color_status_then_nearest_position(self):
        reference_rows = [
            {"index": "1", "color": "GREEN", "refined_status": "30",
             "refined_updown": "false", "coarse_center_x": "0",
             "coarse_center_y": "0", "refined_short_side_px": "20"},
            {"index": "2", "color": "GREEN", "refined_status": "30",
             "refined_updown": "false", "coarse_center_x": "20",
             "coarse_center_y": "0", "refined_short_side_px": "20"},
        ]
        current_rows = [
            {"index": "8", "color": "GREEN", "refined_status": "30",
             "refined_updown": "false", "coarse_center_x": "20.5",
             "coarse_center_y": "0", "refined_short_side_px": "20"},
            {"index": "7", "color": "GREEN", "refined_status": "30",
             "refined_updown": "false", "coarse_center_x": "0.5",
             "coarse_center_y": "0", "refined_short_side_px": "20"},
        ]

        matches = tuning.match_static_targets(reference_rows, current_rows)

        self.assertEqual("7", matches[0][1]["index"])
        self.assertEqual("8", matches[1][1]["index"])
        self.assertLess(matches[0][2], 2.0)

    def test_analyze_requires_35_of_35_for_every_frame(self):
        captures = self._create_captures()
        self._create_replay(captures, failed_first_frame=True)

        result = tuning.analyze_replay(self.session_root, self.replay_root)

        self.assertFalse(result.passed)
        self.assertIn("refinement_succeeded=34", "\n".join(result.failures))

    def test_zero_edge_distance_is_never_safe(self):
        captures = self._create_captures()
        self._create_replay(captures, zero_edge=True)

        result = tuning.analyze_replay(self.session_root, self.replay_root)

        self.assertFalse(result.passed)
        self.assertIn("pick edge safety is zero", "\n".join(result.failures))


if __name__ == "__main__":
    unittest.main()
