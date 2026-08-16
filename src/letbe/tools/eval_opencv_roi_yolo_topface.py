#!/usr/bin/env python3

import argparse
import csv
import json
import pathlib
from dataclasses import dataclass
from typing import Iterable, List, Sequence

import cv2
import numpy as np
from ultralytics import YOLO


DEFAULT_LABELME_DIR = pathlib.Path("/home/lhy/letbe_datasets/block_top/images")
DEFAULT_REPLAY_ROOT = pathlib.Path("/home/lhy/letbe_datasets/opencv_replay_roi_yolo_check11")
DEFAULT_MODEL = pathlib.Path(
    "/home/lhy/letbe_datasets/block_top_yolo_runs/roi_topface11_finetune/weights/best.pt"
)
DEFAULT_OUTPUT_DIR = pathlib.Path("/home/lhy/letbe_datasets/opencv_roi_yolo_topface_eval11")


@dataclass(frozen=True)
class CoarseCandidate:
    index: int
    bbox: tuple
    rect_area: float
    ratio: float


@dataclass(frozen=True)
class Prediction:
    index: int
    mask: np.ndarray
    bbox: tuple
    confidence: float


@dataclass(frozen=True)
class Match:
    gt_index: int
    pred_index: int
    iou: float
    matched: bool


@dataclass(frozen=True)
class ImageEval:
    stem: str
    gt_count: int
    coarse_candidate_count: int
    prediction_count: int
    matched_count: int
    missed_count: int
    mean_iou: float
    min_iou: float
    p10_iou: float
    median_iou: float
    aggregate_iou: float


def expand_bbox(bbox: tuple, margin_px: int, image_shape: tuple) -> tuple:
    x, y, w, h = [int(v) for v in bbox]
    img_h, img_w = image_shape[:2]
    left = max(0, x - margin_px)
    top = max(0, y - margin_px)
    right = min(img_w, x + w + margin_px)
    bottom = min(img_h, y + h + margin_px)
    return (left, top, max(0, right - left), max(0, bottom - top))


def place_roi_mask(roi_mask: np.ndarray, bbox: tuple, image_shape: tuple) -> np.ndarray:
    x, y, w, h = [int(v) for v in bbox]
    full = np.zeros(image_shape[:2], dtype=np.uint8)
    if w <= 0 or h <= 0:
        return full
    if roi_mask.shape[:2] != (h, w):
        roi_mask = cv2.resize(roi_mask, (w, h), interpolation=cv2.INTER_NEAREST)
    full[y : y + h, x : x + w] = np.maximum(full[y : y + h, x : x + w], roi_mask)
    return full


def find_coarse_candidates(
    mask: np.ndarray,
    min_rect_area: float,
    max_rect_area: float,
    min_ratio: float = 0.7,
    max_ratio: float = 6.0,
) -> List[CoarseCandidate]:
    if mask.ndim == 3:
        mask = cv2.cvtColor(mask, cv2.COLOR_BGR2GRAY)
    binary = ((mask > 0).astype(np.uint8)) * 255
    contours, _ = cv2.findContours(binary, cv2.RETR_TREE, cv2.CHAIN_APPROX_NONE)
    candidates = []
    for contour in contours:
        if len(contour) <= 6:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        if x <= 0 or y <= 0 or x + w >= binary.shape[1] or y + h >= binary.shape[0]:
            continue
        rect = cv2.minAreaRect(contour)
        rw, rh = rect[1]
        if rw <= 1e-6 or rh <= 1e-6:
            continue
        rect_area = float(rw * rh)
        if rect_area < min_rect_area or rect_area > max_rect_area:
            continue
        ratio = float(max(rw, rh) / min(rw, rh))
        if ratio < min_ratio or ratio > max_ratio:
            continue
        candidates.append(
            CoarseCandidate(
                index=len(candidates),
                bbox=(int(x), int(y), int(w), int(h)),
                rect_area=rect_area,
                ratio=ratio,
            )
        )
    return candidates


def polygon_mask(image_shape: tuple, points: Iterable[Iterable[float]]) -> np.ndarray:
    mask = np.zeros(image_shape, dtype=np.uint8)
    pts = np.array([[int(round(float(x))), int(round(float(y)))] for x, y in points], dtype=np.int32)
    if len(pts) >= 3:
        cv2.fillPoly(mask, [pts], 255)
    return mask


def mask_iou(lhs: np.ndarray, rhs: np.ndarray) -> float:
    lhs_bool = lhs > 0
    rhs_bool = rhs > 0
    union = np.logical_or(lhs_bool, rhs_bool).sum()
    if union == 0:
        return 0.0
    inter = np.logical_and(lhs_bool, rhs_bool).sum()
    return float(inter / union)


def match_gt_to_predictions(gt_masks: Sequence[np.ndarray], predictions: Sequence[Prediction]) -> List[Match]:
    candidates = []
    for gt_index, gt_mask in enumerate(gt_masks):
        for prediction in predictions:
            score = mask_iou(gt_mask, prediction.mask)
            if score > 0.0:
                candidates.append((score, gt_index, prediction.index))
    candidates.sort(reverse=True)

    used_gt = set()
    used_pred = set()
    selected = {}
    for score, gt_index, pred_index in candidates:
        if gt_index in used_gt or pred_index in used_pred:
            continue
        used_gt.add(gt_index)
        used_pred.add(pred_index)
        selected[gt_index] = Match(gt_index, pred_index, score, True)

    return [
        selected.get(gt_index, Match(gt_index, -1, 0.0, False))
        for gt_index in range(len(gt_masks))
    ]


def _load_labelme_gt(json_path: pathlib.Path, image_shape: tuple) -> List[np.ndarray]:
    data = json.loads(json_path.read_text(encoding="utf-8"))
    masks = []
    for shape in data.get("shapes", []):
        if shape.get("shape_type") != "polygon":
            continue
        masks.append(polygon_mask(image_shape, shape.get("points", [])))
    return masks


def _predict_crop_mask(model: YOLO, crop: np.ndarray, imgsz: int, conf: float) -> tuple:
    results = model.predict(crop, imgsz=imgsz, conf=conf, retina_masks=True, verbose=False)
    result = results[0]
    if result.masks is None or result.boxes is None or len(result.boxes) == 0:
        return np.zeros(crop.shape[:2], dtype=np.uint8), 0.0
    confidences = result.boxes.conf.detach().cpu().numpy()
    best = int(np.argmax(confidences))
    mask = result.masks.data[best].detach().cpu().numpy()
    mask = (mask > 0.5).astype(np.uint8) * 255
    if mask.shape[:2] != crop.shape[:2]:
        mask = cv2.resize(mask, (crop.shape[1], crop.shape[0]), interpolation=cv2.INTER_NEAREST)
    return mask, float(confidences[best])


def _union_masks(masks: Sequence[np.ndarray], image_shape: tuple) -> np.ndarray:
    union = np.zeros(image_shape[:2], dtype=np.uint8)
    for mask in masks:
        union = cv2.bitwise_or(union, mask)
    return union


def _percentile(values: Sequence[float], percentile: float) -> float:
    if not values:
        return 0.0
    return float(np.percentile(np.array(values, dtype=np.float64), percentile))


def _write_overlay(
    raw: np.ndarray,
    gt_masks: Sequence[np.ndarray],
    predictions: Sequence[Prediction],
    matches: Sequence[Match],
    candidates: Sequence[CoarseCandidate],
    output_path: pathlib.Path,
) -> None:
    overlay = raw.copy()
    gt_union = _union_masks(gt_masks, raw.shape[:2])
    pred_union = _union_masks([p.mask for p in predictions], raw.shape[:2])

    red = np.zeros_like(raw)
    red[:, :] = (0, 0, 255)
    green = np.zeros_like(raw)
    green[:, :] = (0, 255, 0)
    overlay = np.where(gt_union[..., None] > 0, cv2.addWeighted(overlay, 0.75, red, 0.25, 0), overlay)
    overlay = np.where(pred_union[..., None] > 0, cv2.addWeighted(overlay, 0.75, green, 0.25, 0), overlay)

    for candidate in candidates:
        x, y, w, h = candidate.bbox
        cv2.rectangle(overlay, (x, y), (x + w, y + h), (255, 160, 0), 1, cv2.LINE_AA)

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
    model_path: pathlib.Path,
    output_dir: pathlib.Path,
    margin_px: int = 18,
    imgsz: int = 320,
    conf: float = 0.25,
    min_rect_area: float = 1500.0,
    max_rect_area: float = 20000.0,
) -> List[ImageEval]:
    labelme_dir = pathlib.Path(labelme_dir).expanduser()
    replay_root = pathlib.Path(replay_root).expanduser()
    output_dir = pathlib.Path(output_dir).expanduser()
    output_dir.mkdir(parents=True, exist_ok=True)
    overlay_dir = output_dir / "overlays"
    overlay_dir.mkdir(parents=True, exist_ok=True)

    model = YOLO(str(pathlib.Path(model_path).expanduser()))
    rows = []
    for json_path in sorted(labelme_dir.glob("blocktop_*.json")):
        stem = json_path.stem
        raw_path = labelme_dir / f"{stem}.png"
        mask_path = replay_root / stem / "00_raw" / "06_final_mask.png"
        raw = cv2.imread(str(raw_path), cv2.IMREAD_COLOR)
        coarse_mask = cv2.imread(str(mask_path), cv2.IMREAD_GRAYSCALE)
        if raw is None:
            raise RuntimeError(f"failed to read raw image: {raw_path}")
        if coarse_mask is None:
            raise RuntimeError(f"failed to read OpenCV final mask: {mask_path}")

        gt_masks = _load_labelme_gt(json_path, raw.shape[:2])
        candidates = find_coarse_candidates(coarse_mask, min_rect_area, max_rect_area)
        predictions = []
        for candidate in candidates:
            bbox = expand_bbox(candidate.bbox, margin_px, raw.shape[:2])
            x, y, w, h = bbox
            if w <= 0 or h <= 0:
                continue
            crop = raw[y : y + h, x : x + w]
            roi_mask, confidence = _predict_crop_mask(model, crop, imgsz, conf)
            if cv2.countNonZero(roi_mask) == 0:
                continue
            full_mask = place_roi_mask(roi_mask, bbox, raw.shape[:2])
            predictions.append(Prediction(len(predictions), full_mask, bbox, confidence))

        matches = match_gt_to_predictions(gt_masks, predictions)
        ious = [m.iou for m in matches]
        pred_union = _union_masks([p.mask for p in predictions], raw.shape[:2])
        gt_union = _union_masks(gt_masks, raw.shape[:2])
        row = ImageEval(
            stem=stem,
            gt_count=len(gt_masks),
            coarse_candidate_count=len(candidates),
            prediction_count=len(predictions),
            matched_count=sum(1 for m in matches if m.matched),
            missed_count=sum(1 for m in matches if not m.matched),
            mean_iou=float(np.mean(ious)) if ious else 0.0,
            min_iou=min(ious) if ious else 0.0,
            p10_iou=_percentile(ious, 10),
            median_iou=_percentile(ious, 50),
            aggregate_iou=mask_iou(gt_union, pred_union),
        )
        rows.append(row)
        _write_overlay(raw, gt_masks, predictions, matches, candidates, overlay_dir / f"{stem}_overlay.png")

    csv_path = output_dir / "opencv_roi_yolo_topface_vs_labelme.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "stem",
                "gt_count",
                "coarse_candidate_count",
                "prediction_count",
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
                    row.coarse_candidate_count,
                    row.prediction_count,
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


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Evaluate OpenCV coarse mask ROIs refined by the current YOLO top-face model."
    )
    parser.add_argument("--labelme-dir", type=pathlib.Path, default=DEFAULT_LABELME_DIR)
    parser.add_argument("--replay-root", type=pathlib.Path, default=DEFAULT_REPLAY_ROOT)
    parser.add_argument("--model", type=pathlib.Path, default=DEFAULT_MODEL)
    parser.add_argument("--output-dir", type=pathlib.Path, default=DEFAULT_OUTPUT_DIR)
    parser.add_argument("--margin-px", type=int, default=18)
    parser.add_argument("--imgsz", type=int, default=320)
    parser.add_argument("--conf", type=float, default=0.25)
    parser.add_argument("--min-rect-area", type=float, default=1500.0)
    parser.add_argument("--max-rect-area", type=float, default=20000.0)
    return parser.parse_args()


def main() -> int:
    args = _parse_args()
    rows = evaluate_dataset(
        args.labelme_dir,
        args.replay_root,
        args.model,
        args.output_dir,
        margin_px=args.margin_px,
        imgsz=args.imgsz,
        conf=args.conf,
        min_rect_area=args.min_rect_area,
        max_rect_area=args.max_rect_area,
    )
    total_gt = sum(row.gt_count for row in rows)
    total_matched = sum(row.matched_count for row in rows)
    total_missed = sum(row.missed_count for row in rows)
    mean_iou = float(np.mean([row.mean_iou for row in rows])) if rows else 0.0
    print(
        "images={} gt={} matched={} missed={} mean_image_iou={:.4f} output={}".format(
            len(rows),
            total_gt,
            total_matched,
            total_missed,
            mean_iou,
            pathlib.Path(args.output_dir).expanduser(),
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
