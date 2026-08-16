#!/usr/bin/env python3

import argparse
import csv
import json
import pathlib
from dataclasses import dataclass
from typing import Iterable, List, Sequence

import cv2
import numpy as np


DEFAULT_LABELME_DIR = pathlib.Path("/home/lhy/letbe_datasets/block_top/images")
DEFAULT_REPLAY_ROOT = pathlib.Path("/home/lhy/letbe_datasets/opencv_replay_roi_yolo_check11")
DEFAULT_OUTPUT_DIR = pathlib.Path("/home/lhy/letbe_datasets/opencv_replay_topface_eval11")


@dataclass(frozen=True)
class Component:
    index: int
    mask: np.ndarray
    area_px: int
    bbox: tuple


@dataclass(frozen=True)
class Match:
    gt_index: int
    component_index: int
    iou: float
    matched: bool


@dataclass(frozen=True)
class ImageEval:
    stem: str
    gt_count: int
    component_count: int
    matched_count: int
    missed_count: int
    mean_iou: float
    min_iou: float
    p10_iou: float
    median_iou: float
    aggregate_iou: float


def polygon_mask(image_shape: tuple, points: Iterable[Iterable[float]]) -> np.ndarray:
    mask = np.zeros(image_shape, dtype=np.uint8)
    pts = np.array([[int(round(float(x))), int(round(float(y)))] for x, y in points], dtype=np.int32)
    if len(pts) >= 3:
        cv2.fillPoly(mask, [pts], 255)
    return mask


def extract_components(mask: np.ndarray, min_area_px: int = 50) -> List[Component]:
    if mask.ndim == 3:
        mask = cv2.cvtColor(mask, cv2.COLOR_BGR2GRAY)
    binary = (mask > 0).astype(np.uint8)
    labels_count, labels, stats, _ = cv2.connectedComponentsWithStats(binary, 8, cv2.CV_32S)
    components = []
    for label in range(1, labels_count):
        area = int(stats[label, cv2.CC_STAT_AREA])
        if area < min_area_px:
            continue
        component_mask = np.zeros(mask.shape[:2], dtype=np.uint8)
        component_mask[labels == label] = 255
        components.append(
            Component(
                index=len(components),
                mask=component_mask,
                area_px=area,
                bbox=(
                    int(stats[label, cv2.CC_STAT_LEFT]),
                    int(stats[label, cv2.CC_STAT_TOP]),
                    int(stats[label, cv2.CC_STAT_WIDTH]),
                    int(stats[label, cv2.CC_STAT_HEIGHT]),
                ),
            )
        )
    return components


def mask_iou(lhs: np.ndarray, rhs: np.ndarray) -> float:
    lhs_bool = lhs > 0
    rhs_bool = rhs > 0
    union = np.logical_or(lhs_bool, rhs_bool).sum()
    if union == 0:
        return 0.0
    inter = np.logical_and(lhs_bool, rhs_bool).sum()
    return float(inter / union)


def match_gt_to_components(gt_masks: Sequence[np.ndarray], components: Sequence[Component]) -> List[Match]:
    candidates = []
    for gt_index, gt_mask in enumerate(gt_masks):
        for component in components:
            score = mask_iou(gt_mask, component.mask)
            if score > 0.0:
                candidates.append((score, gt_index, component.index))
    candidates.sort(reverse=True)

    used_gt = set()
    used_components = set()
    selected = {}
    for score, gt_index, component_index in candidates:
        if gt_index in used_gt or component_index in used_components:
            continue
        used_gt.add(gt_index)
        used_components.add(component_index)
        selected[gt_index] = Match(
            gt_index=gt_index,
            component_index=component_index,
            iou=score,
            matched=True,
        )

    matches = []
    for gt_index in range(len(gt_masks)):
        matches.append(
            selected.get(
                gt_index,
                Match(gt_index=gt_index, component_index=-1, iou=0.0, matched=False),
            )
        )
    return matches


def _load_labelme_gt(json_path: pathlib.Path, image_shape: tuple) -> List[np.ndarray]:
    data = json.loads(json_path.read_text(encoding="utf-8"))
    masks = []
    for shape in data.get("shapes", []):
        if shape.get("shape_type") != "polygon":
            continue
        masks.append(polygon_mask(image_shape, shape.get("points", [])))
    return masks


def _replay_mask_path(replay_root: pathlib.Path, stem: str) -> pathlib.Path:
    return replay_root / stem / "00_raw" / "07_topface.png"


def _aggregate_iou(gt_masks: Sequence[np.ndarray], pred_mask: np.ndarray) -> float:
    if not gt_masks:
        return 0.0
    gt = np.zeros(gt_masks[0].shape, dtype=np.uint8)
    for mask in gt_masks:
        gt = cv2.bitwise_or(gt, mask)
    return mask_iou(gt, pred_mask)


def _percentile(values: Sequence[float], percentile: float) -> float:
    if not values:
        return 0.0
    return float(np.percentile(np.array(values, dtype=np.float64), percentile))


def _write_overlay(
    raw_image: np.ndarray,
    gt_masks: Sequence[np.ndarray],
    components: Sequence[Component],
    matches: Sequence[Match],
    output_path: pathlib.Path,
) -> None:
    overlay = raw_image.copy()
    gt_union = np.zeros(raw_image.shape[:2], dtype=np.uint8)
    for gt in gt_masks:
        gt_union = cv2.bitwise_or(gt_union, gt)
    pred_union = np.zeros(raw_image.shape[:2], dtype=np.uint8)
    for component in components:
        pred_union = cv2.bitwise_or(pred_union, component.mask)

    red = np.zeros_like(raw_image)
    red[:, :] = (0, 0, 255)
    green = np.zeros_like(raw_image)
    green[:, :] = (0, 255, 0)
    overlay = np.where(gt_union[..., None] > 0, cv2.addWeighted(overlay, 0.75, red, 0.25, 0), overlay)
    overlay = np.where(pred_union[..., None] > 0, cv2.addWeighted(overlay, 0.75, green, 0.25, 0), overlay)

    gt_contours, _ = cv2.findContours(gt_union, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    pred_contours, _ = cv2.findContours(pred_union, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(overlay, gt_contours, -1, (0, 0, 255), 2, cv2.LINE_AA)
    cv2.drawContours(overlay, pred_contours, -1, (0, 220, 0), 2, cv2.LINE_AA)

    for match in matches:
        if match.matched:
            continue
        moments = cv2.moments(gt_masks[match.gt_index])
        if moments["m00"] <= 0:
            continue
        cx = int(round(moments["m10"] / moments["m00"]))
        cy = int(round(moments["m01"] / moments["m00"]))
        cv2.drawMarker(overlay, (cx, cy), (0, 0, 255), cv2.MARKER_CROSS, 22, 2, cv2.LINE_AA)
    cv2.imwrite(str(output_path), overlay)


def evaluate_dataset(
    labelme_dir: pathlib.Path,
    replay_root: pathlib.Path,
    output_dir: pathlib.Path,
    min_component_area_px: int = 50,
) -> List[ImageEval]:
    labelme_dir = pathlib.Path(labelme_dir).expanduser()
    replay_root = pathlib.Path(replay_root).expanduser()
    output_dir = pathlib.Path(output_dir).expanduser()
    output_dir.mkdir(parents=True, exist_ok=True)
    overlay_dir = output_dir / "overlays"
    overlay_dir.mkdir(parents=True, exist_ok=True)

    rows = []
    for json_path in sorted(labelme_dir.glob("blocktop_*.json")):
        stem = json_path.stem
        raw_path = labelme_dir / f"{stem}.png"
        pred_path = _replay_mask_path(replay_root, stem)
        raw = cv2.imread(str(raw_path), cv2.IMREAD_COLOR)
        pred = cv2.imread(str(pred_path), cv2.IMREAD_GRAYSCALE)
        if raw is None:
            raise RuntimeError(f"failed to read raw image: {raw_path}")
        if pred is None:
            raise RuntimeError(f"failed to read replay topface mask: {pred_path}")
        gt_masks = _load_labelme_gt(json_path, raw.shape[:2])
        components = extract_components(pred, min_component_area_px)
        matches = match_gt_to_components(gt_masks, components)
        ious = [m.iou for m in matches]
        row = ImageEval(
            stem=stem,
            gt_count=len(gt_masks),
            component_count=len(components),
            matched_count=sum(1 for m in matches if m.matched),
            missed_count=sum(1 for m in matches if not m.matched),
            mean_iou=float(np.mean(ious)) if ious else 0.0,
            min_iou=min(ious) if ious else 0.0,
            p10_iou=_percentile(ious, 10),
            median_iou=_percentile(ious, 50),
            aggregate_iou=_aggregate_iou(gt_masks, pred),
        )
        rows.append(row)
        _write_overlay(raw, gt_masks, components, matches, overlay_dir / f"{stem}_overlay.png")

    csv_path = output_dir / "opencv_topface_vs_labelme.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "stem",
                "gt_count",
                "component_count",
                "matched_count",
                "missed_count",
                "mean_iou",
                "min_iou",
                "p10_iou",
                "median_iou",
                "aggregate_iou",
            ]
        )
        for row in rows:
            writer.writerow(
                [
                    row.stem,
                    row.gt_count,
                    row.component_count,
                    row.matched_count,
                    row.missed_count,
                    f"{row.mean_iou:.6f}",
                    f"{row.min_iou:.6f}",
                    f"{row.p10_iou:.6f}",
                    f"{row.median_iou:.6f}",
                    f"{row.aggregate_iou:.6f}",
                ]
            )
    return rows


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Evaluate OpenCV replay top-face masks against LabelMe polygons.")
    parser.add_argument("--labelme-dir", type=pathlib.Path, default=DEFAULT_LABELME_DIR)
    parser.add_argument("--replay-root", type=pathlib.Path, default=DEFAULT_REPLAY_ROOT)
    parser.add_argument("--output-dir", type=pathlib.Path, default=DEFAULT_OUTPUT_DIR)
    parser.add_argument("--min-component-area-px", type=int, default=50)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    rows = evaluate_dataset(
        args.labelme_dir,
        args.replay_root,
        args.output_dir,
        min_component_area_px=args.min_component_area_px,
    )
    total_gt = sum(row.gt_count for row in rows)
    total_matched = sum(row.matched_count for row in rows)
    total_missed = sum(row.missed_count for row in rows)
    mean_iou = float(np.mean([row.mean_iou for row in rows])) if rows else 0.0
    print(f"images={len(rows)} gt={total_gt} matched={total_matched} missed={total_missed} mean_image_iou={mean_iou:.4f}")
    print(f"output={args.output_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
