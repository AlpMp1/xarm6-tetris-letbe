#!/usr/bin/env python3

import argparse
import json
import pathlib
from dataclasses import dataclass
from typing import Iterable, List, Sequence

import cv2
import numpy as np


LABELME_VERSION = "5.4.1"
DEFAULT_IMAGE_ROOT = pathlib.Path("/home/lhy/letbe_datasets/block_top/images")


@dataclass(frozen=True)
class HsvRange:
    h_min: int
    h_max: int
    s_min: int
    s_max: int
    v_min: int
    v_max: int


COLOR_RANGES = {
    "RED": (
        HsvRange(0, 8, 55, 255, 55, 255),
        HsvRange(170, 179, 55, 255, 55, 255),
    ),
    "YELLOW": (HsvRange(18, 38, 45, 255, 65, 255),),
    "GREEN": (HsvRange(38, 88, 45, 255, 45, 255),),
    "BLUE": (HsvRange(88, 130, 45, 255, 35, 255),),
    "PURPLE": (HsvRange(128, 168, 40, 255, 35, 255),),
    "ORANGE": (HsvRange(8, 21, 65, 255, 90, 255),),
    "BROWN": (HsvRange(0, 24, 45, 255, 25, 155),),
}


def _mask_for_ranges(hsv: np.ndarray, ranges: Sequence[HsvRange]) -> np.ndarray:
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for hsv_range in ranges:
        lower = np.array(
            [hsv_range.h_min, hsv_range.s_min, hsv_range.v_min], dtype=np.uint8
        )
        upper = np.array(
            [hsv_range.h_max, hsv_range.s_max, hsv_range.v_max], dtype=np.uint8
        )
        mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lower, upper))
    return mask


def _clean_mask(mask: np.ndarray) -> np.ndarray:
    close_kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    open_kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    cleaned = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, close_kernel)
    cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_OPEN, open_kernel)
    return cleaned


def _polygon_from_contour(
    contour: np.ndarray,
    simplify_epsilon_ratio: float,
) -> List[List[float]]:
    del simplify_epsilon_ratio
    rect = cv2.minAreaRect(contour)
    polygon = cv2.boxPoints(rect)
    return [[round(float(x), 2), round(float(y), 2)] for x, y in polygon]


def _shape_area(shape: dict) -> float:
    points = np.array(shape["points"], dtype=np.float32)
    return float(abs(cv2.contourArea(points)))


def shape_area(shape: dict) -> float:
    return _shape_area(shape)


def _shape_center(shape: dict) -> tuple:
    points = np.array(shape["points"], dtype=np.float32)
    moments = cv2.moments(points)
    if abs(moments["m00"]) < 1e-6:
        mean = points.mean(axis=0)
        return (float(mean[0]), float(mean[1]))
    return (float(moments["m10"] / moments["m00"]), float(moments["m01"] / moments["m00"]))


def detect_top_face_shapes(
    image: np.ndarray,
    min_area: float = 350.0,
    max_area: float = 8500.0,
    max_per_label: int = 5,
    simplify_epsilon_ratio: float = 0.015,
) -> List[dict]:
    if image is None or image.size == 0:
        raise ValueError("image is empty")
    if image.ndim != 3 or image.shape[2] != 3:
        raise ValueError("expected BGR image")

    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    shapes = []
    for label, ranges in COLOR_RANGES.items():
        mask = _clean_mask(_mask_for_ranges(hsv, ranges))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < min_area or area > max_area:
                continue
            rect = cv2.minAreaRect(contour)
            width, height = rect[1]
            short_side = min(width, height)
            long_side = max(width, height)
            rect_area = width * height
            if short_side < 10.0 or long_side <= 0.0 or rect_area <= 0.0:
                continue
            if long_side / short_side > 7.0:
                continue
            if area / rect_area < 0.45:
                continue
            polygon = _polygon_from_contour(contour, simplify_epsilon_ratio)
            if len(polygon) < 4:
                continue
            shapes.append(
                {
                    "label": label,
                    "points": polygon,
                    "group_id": None,
                    "description": "",
                    "shape_type": "polygon",
                    "flags": {"auto_labelme_draft": True},
                    "mask": None,
                }
            )

    if max_per_label > 0:
        filtered = []
        for label in COLOR_RANGES:
            label_shapes = [shape for shape in shapes if shape["label"] == label]
            label_shapes.sort(key=_shape_area, reverse=True)
            filtered.extend(label_shapes[:max_per_label])
        shapes = filtered

    shapes.sort(key=lambda shape: (_shape_center(shape)[1], _shape_center(shape)[0], shape["label"]))
    return shapes


def build_labelme_document(image_path: pathlib.Path, image: np.ndarray, shapes: List[dict]) -> dict:
    return {
        "version": LABELME_VERSION,
        "flags": {"auto_labelme_draft": True},
        "shapes": shapes,
        "imagePath": image_path.name,
        "imageData": None,
        "imageHeight": int(image.shape[0]),
        "imageWidth": int(image.shape[1]),
    }


def annotate_image(
    image_path: pathlib.Path,
    overwrite: bool = False,
    min_area: float = 350.0,
    max_area: float = 8500.0,
    max_per_label: int = 5,
    simplify_epsilon_ratio: float = 0.015,
) -> pathlib.Path:
    image_path = pathlib.Path(image_path)
    output_path = image_path.with_suffix(".json")
    if output_path.exists() and not overwrite:
        return output_path

    image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
    if image is None:
        raise RuntimeError(f"failed to read image: {image_path}")

    shapes = detect_top_face_shapes(
        image,
        min_area=min_area,
        max_area=max_area,
        max_per_label=max_per_label,
        simplify_epsilon_ratio=simplify_epsilon_ratio,
    )
    document = build_labelme_document(image_path, image, shapes)
    output_path.write_text(
        json.dumps(document, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    return output_path


def iter_images(paths: Iterable[pathlib.Path]) -> Iterable[pathlib.Path]:
    for path in paths:
        path = pathlib.Path(path).expanduser()
        if path.is_dir():
            for image_path in sorted(path.glob("*.png")):
                yield image_path
            for image_path in sorted(path.glob("*.jpg")):
                yield image_path
            for image_path in sorted(path.glob("*.jpeg")):
                yield image_path
        else:
            yield path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Generate editable labelme polygon drafts for block top-face images."
    )
    parser.add_argument(
        "paths",
        nargs="*",
        type=pathlib.Path,
        default=[DEFAULT_IMAGE_ROOT],
        help="Image files or directories. Defaults to the dataset capture image folder.",
    )
    parser.add_argument("--overwrite", action="store_true", help="Replace existing JSON drafts.")
    parser.add_argument("--min-area", type=float, default=350.0, help="Minimum contour area in pixels.")
    parser.add_argument("--max-area", type=float, default=8500.0, help="Maximum contour area in pixels.")
    parser.add_argument(
        "--max-per-label",
        type=int,
        default=5,
        help="Maximum candidates kept for each color; use 0 to keep all.",
    )
    parser.add_argument(
        "--epsilon",
        type=float,
        default=0.015,
        help="Polygon simplification ratio relative to contour perimeter.",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    count = 0
    for image_path in iter_images(args.paths):
        output_path = annotate_image(
            image_path,
            overwrite=args.overwrite,
            min_area=args.min_area,
            max_area=args.max_area,
            max_per_label=args.max_per_label,
            simplify_epsilon_ratio=args.epsilon,
        )
        count += 1
        print(f"{image_path} -> {output_path}")
    print(f"generated_or_kept={count}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
