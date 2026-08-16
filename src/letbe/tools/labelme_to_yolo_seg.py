#!/usr/bin/env python3

import argparse
import json
import pathlib
import shutil
from dataclasses import dataclass
from typing import List


CLASS_NAMES = ["RED", "YELLOW", "GREEN", "BLUE", "ORANGE", "PURPLE", "BROWN"]
CLASS_TO_ID = {name: index for index, name in enumerate(CLASS_NAMES)}
SINGLE_TOP_FACE_CLASS_NAMES = ["TOP_FACE"]
CLASS_MODE_COLOR = "color"
CLASS_MODE_SINGLE_TOP_FACE = "single_top_face"
DEFAULT_SOURCE_DIR = pathlib.Path("/home/lhy/letbe_datasets/block_top/images")
DEFAULT_OUTPUT_DIR = pathlib.Path("/home/lhy/letbe_datasets/block_top_yolo_smoke")


@dataclass
class ConvertReport:
    train_count: int
    val_count: int
    label_count: int


def _clamp01(value: float) -> float:
    return max(0.0, min(1.0, value))


def _class_names_for_mode(class_mode: str) -> List[str]:
    if class_mode == CLASS_MODE_COLOR:
        return CLASS_NAMES
    if class_mode == CLASS_MODE_SINGLE_TOP_FACE:
        return SINGLE_TOP_FACE_CLASS_NAMES
    raise ValueError(f"unknown class_mode: {class_mode}")


def _class_id_for_label(label: str, class_mode: str) -> int:
    if label not in CLASS_TO_ID:
        raise ValueError(f"unknown label: {label}")
    if class_mode == CLASS_MODE_COLOR:
        return CLASS_TO_ID[label]
    if class_mode == CLASS_MODE_SINGLE_TOP_FACE:
        return 0
    raise ValueError(f"unknown class_mode: {class_mode}")


def shape_to_yolo_line(
    shape: dict,
    image_width: int,
    image_height: int,
    class_mode: str = CLASS_MODE_COLOR,
) -> str:
    label = shape.get("label")
    class_id = _class_id_for_label(label, class_mode)
    if shape.get("shape_type") != "polygon":
        raise ValueError(f"unsupported shape_type: {shape.get('shape_type')}")
    points = shape.get("points", [])
    if len(points) < 4:
        raise ValueError(f"polygon needs at least 4 points: {label}")
    if image_width <= 0 or image_height <= 0:
        raise ValueError("image dimensions must be positive")

    values = [str(class_id)]
    for point in points:
        if len(point) != 2:
            raise ValueError(f"invalid point: {point}")
        x = _clamp01(float(point[0]) / float(image_width))
        y = _clamp01(float(point[1]) / float(image_height))
        values.append(f"{x:.6f}")
        values.append(f"{y:.6f}")
    return " ".join(values)


def _load_labelme(json_path: pathlib.Path) -> dict:
    with json_path.open("r", encoding="utf-8") as stream:
        return json.load(stream)


def _write_data_yaml(output_dir: pathlib.Path, class_mode: str) -> None:
    lines = [
        f"path: {output_dir}",
        "train: images/train",
        "val: images/val",
        "",
        "names:",
    ]
    for index, name in enumerate(_class_names_for_mode(class_mode)):
        lines.append(f"  {index}: {name}")
    (output_dir / "data.yaml").write_text("\n".join(lines) + "\n", encoding="utf-8")


def _prepare_output(output_dir: pathlib.Path, overwrite: bool) -> None:
    if output_dir.exists():
        if not overwrite:
            raise RuntimeError(f"output directory exists: {output_dir}")
        shutil.rmtree(output_dir)
    for split in ("train", "val"):
        (output_dir / "images" / split).mkdir(parents=True, exist_ok=True)
        (output_dir / "labels" / split).mkdir(parents=True, exist_ok=True)


def _split_paths(json_paths: List[pathlib.Path], val_count: int) -> tuple:
    if not json_paths:
        raise RuntimeError("no labelme json files found")
    if val_count < 0:
        raise ValueError("val_count must be non-negative")
    if len(json_paths) > 1:
        val_count = max(1, min(val_count, len(json_paths) - 1))
    else:
        val_count = 0
    train_count = len(json_paths) - val_count
    return json_paths[:train_count], json_paths[train_count:]


def convert_dataset(
    source_dir: pathlib.Path,
    output_dir: pathlib.Path,
    val_count: int = 1,
    overwrite: bool = False,
    class_mode: str = CLASS_MODE_COLOR,
) -> ConvertReport:
    source_dir = pathlib.Path(source_dir).expanduser()
    output_dir = pathlib.Path(output_dir).expanduser()
    _class_names_for_mode(class_mode)
    _prepare_output(output_dir, overwrite)

    json_paths = sorted(source_dir.glob("blocktop_*.json"))
    if not json_paths:
        json_paths = sorted(source_dir.glob("*.json"))
    train_paths, val_paths = _split_paths(json_paths, val_count)
    label_count = 0

    for split, paths in (("train", train_paths), ("val", val_paths)):
        for json_path in paths:
            data = _load_labelme(json_path)
            image_path = source_dir / data["imagePath"]
            if not image_path.exists():
                raise RuntimeError(f"missing image for {json_path}: {image_path}")
            image_width = int(data["imageWidth"])
            image_height = int(data["imageHeight"])
            lines = []
            for index, shape in enumerate(data.get("shapes", []), 1):
                try:
                    lines.append(
                        shape_to_yolo_line(
                            shape,
                            image_width,
                            image_height,
                            class_mode=class_mode,
                        )
                    )
                except ValueError as exc:
                    raise ValueError(f"{json_path.name} shape {index}: {exc}") from exc
            if not lines:
                raise RuntimeError(f"no shapes in {json_path}")
            label_count += len(lines)

            shutil.copy2(image_path, output_dir / "images" / split / image_path.name)
            label_path = output_dir / "labels" / split / f"{image_path.stem}.txt"
            label_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    _write_data_yaml(output_dir, class_mode)
    return ConvertReport(
        train_count=len(train_paths),
        val_count=len(val_paths),
        label_count=label_count,
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Convert labelme polygons to YOLO segmentation dataset.")
    parser.add_argument("--source-dir", type=pathlib.Path, default=DEFAULT_SOURCE_DIR)
    parser.add_argument("--output-dir", type=pathlib.Path, default=DEFAULT_OUTPUT_DIR)
    parser.add_argument("--val-count", type=int, default=1)
    parser.add_argument("--overwrite", action="store_true")
    parser.add_argument(
        "--class-mode",
        choices=[CLASS_MODE_COLOR, CLASS_MODE_SINGLE_TOP_FACE],
        default=CLASS_MODE_COLOR,
        help="Use color for 7 classes, or single_top_face to merge all piece colors into TOP_FACE.",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    report = convert_dataset(
        args.source_dir,
        args.output_dir,
        val_count=args.val_count,
        overwrite=args.overwrite,
        class_mode=args.class_mode,
    )
    print(
        f"output={args.output_dir} train={report.train_count} "
        f"val={report.val_count} labels={report.label_count}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
