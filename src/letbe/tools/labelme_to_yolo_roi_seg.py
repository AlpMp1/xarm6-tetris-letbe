#!/usr/bin/env python3

import argparse
import json
import pathlib
import shutil
from dataclasses import dataclass
from typing import Iterable, List

import cv2


VALID_LABELS = {"RED", "YELLOW", "GREEN", "BLUE", "ORANGE", "PURPLE", "BROWN"}
DEFAULT_SOURCE_DIR = pathlib.Path("/home/lhy/letbe_datasets/block_top/images")
DEFAULT_OUTPUT_DIR = pathlib.Path("/home/lhy/letbe_datasets/block_top_yolo_roi7")


@dataclass(frozen=True)
class CropBox:
    left: int
    top: int
    right: int
    bottom: int

    @property
    def width(self) -> int:
        return self.right - self.left

    @property
    def height(self) -> int:
        return self.bottom - self.top


@dataclass(frozen=True)
class RoiSample:
    json_path: pathlib.Path
    image_path: pathlib.Path
    source_stem: str
    shape_index: int
    label: str
    shape: dict
    image_width: int
    image_height: int


@dataclass(frozen=True)
class ConvertReport:
    train_count: int
    val_count: int
    label_count: int


def _clamp(value: int, low: int, high: int) -> int:
    return max(low, min(high, value))


def _clamp01(value: float) -> float:
    return max(0.0, min(1.0, value))


def _validate_points(points: Iterable[Iterable[float]]) -> List[List[float]]:
    normalized = []
    for point in points:
        if len(point) != 2:
            raise ValueError(f"invalid point: {point}")
        normalized.append([float(point[0]), float(point[1])])
    if len(normalized) < 4:
        raise ValueError("polygon needs at least 4 points")
    return normalized


def expanded_crop_box(
    points: Iterable[Iterable[float]],
    image_width: int,
    image_height: int,
    padding_px: int,
) -> CropBox:
    if image_width <= 0 or image_height <= 0:
        raise ValueError("image dimensions must be positive")
    if padding_px < 0:
        raise ValueError("padding_px must be non-negative")
    pts = _validate_points(points)
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    left = _clamp(int(min(xs) // 1) - padding_px, 0, image_width)
    top = _clamp(int(min(ys) // 1) - padding_px, 0, image_height)
    right = _clamp(int(max(xs) // 1) + padding_px, 0, image_width)
    bottom = _clamp(int(max(ys) // 1) + padding_px, 0, image_height)
    if right <= left or bottom <= top:
        raise ValueError(f"empty crop box: {left},{top},{right},{bottom}")
    return CropBox(left=left, top=top, right=right, bottom=bottom)


def shape_to_roi_yolo_line(shape: dict, crop_box: CropBox) -> str:
    label = shape.get("label")
    if label not in VALID_LABELS:
        raise ValueError(f"unknown label: {label}")
    if shape.get("shape_type") != "polygon":
        raise ValueError(f"unsupported shape_type: {shape.get('shape_type')}")
    if crop_box.width <= 0 or crop_box.height <= 0:
        raise ValueError(f"invalid crop box: {crop_box}")
    points = _validate_points(shape.get("points", []))

    values = ["0"]
    for x_raw, y_raw in points:
        x = _clamp01((x_raw - crop_box.left) / float(crop_box.width))
        y = _clamp01((y_raw - crop_box.top) / float(crop_box.height))
        values.append(f"{x:.6f}")
        values.append(f"{y:.6f}")
    return " ".join(values)


def _load_labelme(json_path: pathlib.Path) -> dict:
    with json_path.open("r", encoding="utf-8") as stream:
        return json.load(stream)


def _safe_label(label: str) -> str:
    return "".join(ch if ch.isalnum() else "_" for ch in label)


def _write_data_yaml(output_dir: pathlib.Path) -> None:
    (output_dir / "data.yaml").write_text(
        "\n".join(
            [
                f"path: {output_dir}",
                "train: images/train",
                "val: images/val",
                "",
                "names:",
                "  0: TOP_FACE",
                "",
            ]
        ),
        encoding="utf-8",
    )


def _prepare_output(output_dir: pathlib.Path, overwrite: bool) -> None:
    if output_dir.exists():
        if not overwrite:
            raise RuntimeError(f"output directory exists: {output_dir}")
        shutil.rmtree(output_dir)
    for split in ("train", "val"):
        (output_dir / "images" / split).mkdir(parents=True, exist_ok=True)
        (output_dir / "labels" / split).mkdir(parents=True, exist_ok=True)


def _collect_samples(source_dir: pathlib.Path) -> List[RoiSample]:
    json_paths = sorted(source_dir.glob("blocktop_*.json"))
    if not json_paths:
        json_paths = sorted(source_dir.glob("*.json"))
    if not json_paths:
        raise RuntimeError(f"no labelme json files found in {source_dir}")

    samples = []
    for json_path in json_paths:
        data = _load_labelme(json_path)
        image_path = source_dir / data["imagePath"]
        if not image_path.exists():
            raise RuntimeError(f"missing image for {json_path}: {image_path}")
        image_width = int(data["imageWidth"])
        image_height = int(data["imageHeight"])
        for index, shape in enumerate(data.get("shapes", []), 1):
            label = shape.get("label")
            if label not in VALID_LABELS:
                raise ValueError(f"{json_path.name} shape {index}: unknown label: {label}")
            samples.append(
                RoiSample(
                    json_path=json_path,
                    image_path=image_path,
                    source_stem=image_path.stem,
                    shape_index=index,
                    label=label,
                    shape=shape,
                    image_width=image_width,
                    image_height=image_height,
                )
            )
    if not samples:
        raise RuntimeError(f"no polygon shapes found in {source_dir}")
    return samples


def _split_samples(samples: List[RoiSample], val_ratio: float) -> tuple:
    if not 0.0 <= val_ratio < 1.0:
        raise ValueError("val_ratio must be in [0.0, 1.0)")
    if len(samples) <= 1 or val_ratio == 0.0:
        return samples, []
    val_count = max(1, int(round(len(samples) * val_ratio)))
    val_count = min(val_count, len(samples) - 1)
    return samples[:-val_count], samples[-val_count:]


def _sample_name(sample: RoiSample) -> str:
    return f"{sample.source_stem}_s{sample.shape_index:03d}_{_safe_label(sample.label)}"


def _write_sample(sample: RoiSample, output_dir: pathlib.Path, split: str, padding_px: int) -> None:
    image = cv2.imread(str(sample.image_path), cv2.IMREAD_COLOR)
    if image is None:
        raise RuntimeError(f"failed to read image: {sample.image_path}")
    box = expanded_crop_box(
        sample.shape.get("points", []),
        image_width=sample.image_width,
        image_height=sample.image_height,
        padding_px=padding_px,
    )
    crop = image[box.top:box.bottom, box.left:box.right]
    if crop.size == 0:
        raise RuntimeError(f"empty crop for {sample.json_path.name} shape {sample.shape_index}")
    line = shape_to_roi_yolo_line(sample.shape, box)
    name = _sample_name(sample)
    image_out = output_dir / "images" / split / f"{name}.png"
    label_out = output_dir / "labels" / split / f"{name}.txt"
    if not cv2.imwrite(str(image_out), crop):
        raise RuntimeError(f"failed to write image: {image_out}")
    label_out.write_text(line + "\n", encoding="utf-8")


def convert_dataset(
    source_dir: pathlib.Path,
    output_dir: pathlib.Path,
    padding_px: int = 40,
    val_ratio: float = 0.1,
    overwrite: bool = False,
) -> ConvertReport:
    source_dir = pathlib.Path(source_dir).expanduser()
    output_dir = pathlib.Path(output_dir).expanduser()
    _prepare_output(output_dir, overwrite)
    samples = _collect_samples(source_dir)
    train_samples, val_samples = _split_samples(samples, val_ratio)

    for split, split_samples in (("train", train_samples), ("val", val_samples)):
        for sample in split_samples:
            _write_sample(sample, output_dir, split, padding_px)

    _write_data_yaml(output_dir)
    return ConvertReport(
        train_count=len(train_samples),
        val_count=len(val_samples),
        label_count=len(samples),
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Convert full-frame LabelMe top-face polygons into single-block ROI YOLO segmentation data."
    )
    parser.add_argument("--source-dir", type=pathlib.Path, default=DEFAULT_SOURCE_DIR)
    parser.add_argument("--output-dir", type=pathlib.Path, default=DEFAULT_OUTPUT_DIR)
    parser.add_argument("--padding-px", type=int, default=40)
    parser.add_argument("--val-ratio", type=float, default=0.1)
    parser.add_argument("--overwrite", action="store_true")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    report = convert_dataset(
        args.source_dir,
        args.output_dir,
        padding_px=args.padding_px,
        val_ratio=args.val_ratio,
        overwrite=args.overwrite,
    )
    print(
        f"output={args.output_dir} train={report.train_count} "
        f"val={report.val_count} labels={report.label_count}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
