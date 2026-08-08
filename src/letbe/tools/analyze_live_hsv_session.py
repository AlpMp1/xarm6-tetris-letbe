#!/usr/bin/env python3

import argparse
import collections
import csv
import dataclasses
import hashlib
import math
import pathlib
import statistics
import sys
from typing import Counter, Dict, List, Optional, Sequence, Tuple

import cv2


ROUND_COUNT = 3
FRAMES_PER_ROUND = 5
EXPECTED_TARGETS = 35
MAX_PICK_JITTER_PX = 2.0
MAX_PICK_JITTER_SHORT_SIDE_RATIO = 0.03
MIN_PICK_EDGE_SHORT_SIDE_RATIO = 0.15


@dataclasses.dataclass
class CaptureValidation:
    frame_count: int
    image_size: Optional[Tuple[int, int]]
    errors: List[str]


@dataclasses.dataclass
class ReplayAnalysis:
    passed: bool
    frame_count: int
    target_count: int
    failures: List[str]
    max_pick_jitter_px: float
    max_pick_jitter_short_side_ratio: float
    min_pick_edge_ratio: float


def _capture_path(session_root: pathlib.Path,
                  round_index: int,
                  frame_index: int) -> pathlib.Path:
    return (
        session_root
        / "round_{:02d}".format(round_index)
        / "frame_{:02d}".format(frame_index)
        / "01_raw_rectified.png"
    )


def _capture_paths(session_root: pathlib.Path,
                   completed_rounds: int = ROUND_COUNT) -> List[pathlib.Path]:
    return [
        _capture_path(session_root, round_index, frame_index)
        for round_index in range(1, completed_rounds + 1)
        for frame_index in range(1, FRAMES_PER_ROUND + 1)
    ]


def validate_captures(session_root: pathlib.Path,
                      completed_rounds: int = ROUND_COUNT) -> CaptureValidation:
    session_root = pathlib.Path(session_root)
    if completed_rounds < 1 or completed_rounds > ROUND_COUNT:
        raise ValueError("completed_rounds must be between 1 and 3")

    errors = []
    sizes = set()
    frame_count = 0
    for round_index in range(1, completed_rounds + 1):
        hashes = set()
        mtimes = []
        paths = [
            _capture_path(session_root, round_index, frame_index)
            for frame_index in range(1, FRAMES_PER_ROUND + 1)
        ]
        existing = [path for path in paths if path.is_file()]
        if len(existing) != FRAMES_PER_ROUND:
            errors.append(
                "round_{:02d}: expected 5 frames, found {}".format(
                    round_index, len(existing)
                )
            )
        for path in existing:
            image = cv2.imread(str(path), cv2.IMREAD_COLOR)
            if image is None:
                errors.append("{}: unreadable image".format(path))
                continue
            frame_count += 1
            sizes.add((image.shape[1], image.shape[0]))
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            if digest in hashes:
                errors.append("{}: duplicate image content".format(path))
            hashes.add(digest)
            mtimes.append(path.stat().st_mtime_ns)
        if mtimes != sorted(mtimes) or len(mtimes) != len(set(mtimes)):
            errors.append(
                "round_{:02d}: mtimes are not strictly increasing".format(
                    round_index
                )
            )
    if len(sizes) > 1:
        errors.append("capture resolutions differ: {}".format(sorted(sizes)))
    image_size = next(iter(sizes)) if len(sizes) == 1 else None
    return CaptureValidation(frame_count, image_size, errors)


def _identity(row: Dict[str, str]) -> Tuple[str, str, str]:
    return (
        row.get("color", ""),
        row.get("refined_status", ""),
        row.get("refined_updown", "").lower(),
    )


def _float(row: Dict[str, str], field: str) -> float:
    value = float(row[field])
    if not math.isfinite(value):
        raise ValueError("{} is not finite".format(field))
    return value


def _int(row: Dict[str, str], field: str) -> int:
    return int(row[field])


def _bool(row: Dict[str, str], field: str) -> bool:
    value = row[field].strip().lower()
    if value == "true":
        return True
    if value == "false":
        return False
    raise ValueError("{} is not true or false".format(field))


def match_static_targets(
    reference_rows: Sequence[Dict[str, str]],
    current_rows: Sequence[Dict[str, str]],
) -> List[Tuple[Dict[str, str], Dict[str, str], float]]:
    available = list(current_rows)
    matches = []
    for reference in reference_rows:
        reference_x = _float(reference, "coarse_center_x")
        reference_y = _float(reference, "coarse_center_y")
        candidates = []
        for current in available:
            if _identity(current) != _identity(reference):
                continue
            distance = math.hypot(
                _float(current, "coarse_center_x") - reference_x,
                _float(current, "coarse_center_y") - reference_y,
            )
            candidates.append((distance, current))
        candidates.sort(key=lambda item: (item[0], item[1].get("index", "")))
        if not candidates:
            raise ValueError(
                "no identity-compatible target for reference index {}".format(
                    reference.get("index", "")
                )
            )
        if len(candidates) > 1 and math.isclose(
            candidates[0][0], candidates[1][0], rel_tol=0.0, abs_tol=1e-9
        ):
            raise ValueError(
                "ambiguous nearest target for reference index {}".format(
                    reference.get("index", "")
                )
            )
        distance, current = candidates[0]
        max_distance = 0.5 * _float(reference, "refined_short_side_px")
        if distance > max_distance:
            raise ValueError(
                "nearest target for reference index {} is {:.3f}px away, "
                "limit {:.3f}px".format(
                    reference.get("index", ""), distance, max_distance
                )
            )
        available.remove(current)
        matches.append((reference, current, distance))
    if available:
        raise ValueError("{} unmatched current targets remain".format(len(available)))
    return matches


def _read_csv(path: pathlib.Path) -> List[Dict[str, str]]:
    with path.open("r", newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def _frame_key(session_root: pathlib.Path,
               input_path: pathlib.Path) -> Tuple[int, int]:
    relative = input_path.resolve().relative_to(session_root.resolve())
    if len(relative.parts) != 3 or relative.parts[2] != "01_raw_rectified.png":
        raise ValueError("unexpected capture path layout: {}".format(input_path))
    round_name, frame_name = relative.parts[0], relative.parts[1]
    if not round_name.startswith("round_") or not frame_name.startswith("frame_"):
        raise ValueError("unexpected capture path layout: {}".format(input_path))
    return int(round_name[6:]), int(frame_name[6:])


def _required_diagnostic_fields() -> set:
    return {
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
    }


def _write_analysis_reports(
    replay_root: pathlib.Path,
    summary_rows: Sequence[Dict[str, str]],
    analysis: ReplayAnalysis,
    failure_codes: Counter[str],
) -> None:
    csv_path = replay_root / "live_tuning_summary.csv"
    fields = [
        "input_path",
        "total_targets",
        "refinement_attempted",
        "refinement_succeeded",
        "refinement_failed",
        "execution_ready",
        "block_reason",
        "output_directory",
    ]
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(summary_rows)

    markdown_path = replay_root / "live_tuning_summary.md"
    lines = [
        "# Live HSV tuning automatic summary",
        "",
        "- automatic_pass: {}".format(str(analysis.passed).lower()),
        "- frames: {}".format(analysis.frame_count),
        "- reported_targets: {}".format(analysis.target_count),
        "- max_pick_jitter_px: {:.6f}".format(analysis.max_pick_jitter_px),
        "- max_pick_jitter_short_side_ratio: {:.6f}".format(
            analysis.max_pick_jitter_short_side_ratio
        ),
        "- min_pick_edge_ratio: {:.6f}".format(analysis.min_pick_edge_ratio),
        "- manual_side_face_review: required",
        "",
        "## Failure code counts",
        "",
    ]
    if failure_codes:
        for code in sorted(failure_codes):
            lines.append("- {}: {}".format(code, failure_codes[code]))
    else:
        lines.append("- NONE: 0")
    lines.extend(["", "## Automatic failures", ""])
    if analysis.failures:
        lines.extend("- {}".format(failure) for failure in analysis.failures)
    else:
        lines.append("- none")
    markdown_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def analyze_replay(session_root: pathlib.Path,
                   replay_root: pathlib.Path) -> ReplayAnalysis:
    session_root = pathlib.Path(session_root)
    replay_root = pathlib.Path(replay_root)
    failures = []
    capture_validation = validate_captures(session_root)
    failures.extend("capture: {}".format(error) for error in capture_validation.errors)

    summary_path = replay_root / "replay_summary.csv"
    if not summary_path.is_file():
        return ReplayAnalysis(
            False, 0, 0,
            ["missing replay summary: {}".format(summary_path)] + failures,
            0.0, 0.0, 0.0,
        )
    summary_rows = _read_csv(summary_path)
    if len(summary_rows) != ROUND_COUNT * FRAMES_PER_ROUND:
        failures.append(
            "expected 15 replay rows, found {}".format(len(summary_rows))
        )

    expected_inputs = {
        str(path.resolve()) for path in _capture_paths(session_root)
    }
    actual_inputs = [
        str(pathlib.Path(row.get("input_path", "")).resolve())
        for row in summary_rows
        if row.get("input_path", "")
    ]
    if set(actual_inputs) != expected_inputs:
        missing = sorted(expected_inputs - set(actual_inputs))
        unexpected = sorted(set(actual_inputs) - expected_inputs)
        if missing:
            failures.append("missing replay inputs: {}".format(", ".join(missing)))
        if unexpected:
            failures.append(
                "unexpected replay inputs: {}".format(", ".join(unexpected))
            )
    if len(actual_inputs) != len(set(actual_inputs)):
        failures.append("replay summary contains duplicate input paths")

    diagnostics_by_frame = {}
    target_count = 0
    failure_codes = collections.Counter()
    safe_edge_ratios = []
    required_fields = _required_diagnostic_fields()
    for row in summary_rows:
        input_text = row.get("input_path", "")
        frame_label = input_text or "missing-input-path"
        try:
            total = _int(row, "total_targets")
            attempted = _int(row, "refinement_attempted")
            succeeded = _int(row, "refinement_succeeded")
            failed = _int(row, "refinement_failed")
            ready = _bool(row, "execution_ready")
            target_count += total
            if total != EXPECTED_TARGETS:
                failures.append("{}: total_targets={}".format(frame_label, total))
            if attempted != EXPECTED_TARGETS:
                failures.append(
                    "{}: refinement_attempted={}".format(frame_label, attempted)
                )
            if succeeded != EXPECTED_TARGETS:
                failures.append(
                    "{}: refinement_succeeded={}".format(frame_label, succeeded)
                )
            if failed != 0:
                failures.append(
                    "{}: refinement_failed={}".format(frame_label, failed)
                )
            if not ready:
                failures.append(
                    "{}: execution_ready=false ({})".format(
                        frame_label, row.get("block_reason", "")
                    )
                )
        except (KeyError, ValueError) as error:
            failures.append("{}: invalid replay summary row: {}".format(
                frame_label, error
            ))
            continue

        output_directory = pathlib.Path(row.get("output_directory", ""))
        diagnostics_path = output_directory / "top_face_diagnostics.csv"
        if not diagnostics_path.is_file():
            failures.append("{}: missing {}".format(frame_label, diagnostics_path))
            continue
        diagnostic_rows = _read_csv(diagnostics_path)
        fields = set(diagnostic_rows[0].keys()) if diagnostic_rows else set()
        missing_fields = sorted(required_fields - fields)
        if missing_fields:
            failures.append(
                "{}: diagnostic fields missing: {}".format(
                    frame_label, ",".join(missing_fields)
                )
            )
            continue
        if len(diagnostic_rows) != EXPECTED_TARGETS:
            failures.append(
                "{}: expected 35 diagnostic rows, found {}".format(
                    frame_label, len(diagnostic_rows)
                )
            )
        try:
            frame_key = _frame_key(session_root, pathlib.Path(input_text))
        except (ValueError, OSError) as error:
            failures.append("{}: {}".format(frame_label, error))
            continue
        diagnostics_by_frame[frame_key] = diagnostic_rows
        for target in diagnostic_rows:
            try:
                target_success = _bool(target, "success")
                target_attempted = _bool(target, "attempted")
            except (KeyError, ValueError) as error:
                failures.append("{}: invalid target flags: {}".format(
                    frame_label, error
                ))
                continue
            code = target.get("failure_code", "") or "EMPTY"
            if not target_attempted or not target_success or code != "NONE":
                failure_codes[code] += 1
            if not target_success:
                continue
            try:
                edge_px = _float(target, "pick_edge_distance_px")
                edge_ratio = _float(
                    target, "pick_edge_distance_short_side_ratio"
                )
            except (KeyError, ValueError) as error:
                failures.append("{}: invalid pick safety: {}".format(
                    frame_label, error
                ))
                continue
            safe_edge_ratios.append(edge_ratio)
            if edge_px <= 0.0:
                failures.append(
                    "{} target {}: pick edge safety is zero".format(
                        frame_label, target.get("index", "")
                    )
                )
            elif edge_ratio < MIN_PICK_EDGE_SHORT_SIDE_RATIO:
                failures.append(
                    "{} target {}: pick edge ratio {:.6f} < {:.2f}".format(
                        frame_label,
                        target.get("index", ""),
                        edge_ratio,
                        MIN_PICK_EDGE_SHORT_SIDE_RATIO,
                    )
                )

    max_jitter_px = 0.0
    max_jitter_ratio = 0.0
    for round_index in range(1, ROUND_COUNT + 1):
        keys = [
            (round_index, frame_index)
            for frame_index in range(1, FRAMES_PER_ROUND + 1)
        ]
        if any(key not in diagnostics_by_frame for key in keys):
            failures.append(
                "round_{:02d}: incomplete diagnostics for jitter".format(
                    round_index
                )
            )
            continue
        reference_rows = diagnostics_by_frame[keys[0]]
        tracks = [[reference] for reference in reference_rows]
        matching_failed = False
        for key in keys[1:]:
            try:
                matches = match_static_targets(
                    reference_rows, diagnostics_by_frame[key]
                )
            except (KeyError, ValueError) as error:
                failures.append(
                    "round_{:02d} frame_{:02d}: target matching failed: {}".format(
                        round_index, key[1], error
                    )
                )
                matching_failed = True
                break
            for index, match in enumerate(matches):
                tracks[index].append(match[1])
        if matching_failed:
            continue
        for track in tracks:
            try:
                pick_x_values = [_float(row, "pick_x") for row in track]
                pick_y_values = [_float(row, "pick_y") for row in track]
                short_sides = [
                    _float(row, "refined_short_side_px") for row in track
                ]
            except (KeyError, ValueError) as error:
                failures.append(
                    "round_{:02d}: invalid jitter geometry: {}".format(
                        round_index, error
                    )
                )
                continue
            median_x = statistics.median(pick_x_values)
            median_y = statistics.median(pick_y_values)
            median_short_side = statistics.median(short_sides)
            jitter_px = max(
                math.hypot(x - median_x, y - median_y)
                for x, y in zip(pick_x_values, pick_y_values)
            )
            jitter_ratio = (
                jitter_px / median_short_side if median_short_side > 0.0 else math.inf
            )
            max_jitter_px = max(max_jitter_px, jitter_px)
            max_jitter_ratio = max(max_jitter_ratio, jitter_ratio)
            if (
                jitter_px > MAX_PICK_JITTER_PX
                or jitter_ratio > MAX_PICK_JITTER_SHORT_SIDE_RATIO
            ):
                failures.append(
                    "round_{:02d} target {}: jitter {:.6f}px ratio {:.6f}".format(
                        round_index,
                        track[0].get("index", ""),
                        jitter_px,
                        jitter_ratio,
                    )
                )

    min_edge_ratio = min(safe_edge_ratios) if safe_edge_ratios else 0.0
    analysis = ReplayAnalysis(
        passed=not failures,
        frame_count=len(summary_rows),
        target_count=target_count,
        failures=failures,
        max_pick_jitter_px=max_jitter_px,
        max_pick_jitter_short_side_ratio=max_jitter_ratio,
        min_pick_edge_ratio=min_edge_ratio,
    )
    _write_analysis_reports(
        replay_root, summary_rows, analysis, failure_codes
    )
    return analysis


def _capture_command(args: argparse.Namespace) -> int:
    report = validate_captures(args.session_root, args.completed_rounds)
    if report.errors:
        for error in report.errors:
            print("FAIL {}".format(error))
        return 2
    width, height = report.image_size or (0, 0)
    print(
        "PASS captures={} size={}x{}".format(
            report.frame_count, width, height
        )
    )
    return 0


def _replay_command(args: argparse.Namespace) -> int:
    analysis = analyze_replay(args.session_root, args.replay_root)
    status = "PASS" if analysis.passed else "FAIL"
    print(
        "{} frames={} targets={} max_jitter_px={:.6f} "
        "max_jitter_ratio={:.6f} min_edge_ratio={:.6f}".format(
            status,
            analysis.frame_count,
            analysis.target_count,
            analysis.max_pick_jitter_px,
            analysis.max_pick_jitter_short_side_ratio,
            analysis.min_pick_edge_ratio,
        )
    )
    for failure in analysis.failures:
        print("FAIL {}".format(failure))
    return 0 if analysis.passed else 3


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Validate and analyze letbe live HSV tuning sessions"
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    capture_parser = subparsers.add_parser("validate-captures")
    capture_parser.add_argument(
        "--session-root", required=True, type=pathlib.Path
    )
    capture_parser.add_argument(
        "--completed-rounds", type=int, choices=(1, 2, 3), default=3
    )
    capture_parser.set_defaults(handler=_capture_command)

    replay_parser = subparsers.add_parser("analyze-replay")
    replay_parser.add_argument(
        "--session-root", required=True, type=pathlib.Path
    )
    replay_parser.add_argument(
        "--replay-root", required=True, type=pathlib.Path
    )
    replay_parser.set_defaults(handler=_replay_command)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return args.handler(args)


if __name__ == "__main__":
    sys.exit(main())
