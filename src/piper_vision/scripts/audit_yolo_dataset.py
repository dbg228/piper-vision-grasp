#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Audit a YOLO dataset and summarize split/class distribution plus bbox stats.
"""

import argparse
from collections import Counter, defaultdict
from pathlib import Path

import yaml


def load_dataset_yaml(dataset_yaml_path):
    with open(dataset_yaml_path, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    names = data.get("names", {})
    if isinstance(names, list):
        class_map = {idx: name for idx, name in enumerate(names)}
    else:
        class_map = {int(idx): name for idx, name in names.items()}
    return data, class_map


def summarize_split(dataset_root, split, class_map):
    image_dir = dataset_root / "images" / split
    label_dir = dataset_root / "labels" / split

    image_count = len([p for p in image_dir.iterdir() if p.is_file() and p.suffix.lower() in {".jpg", ".jpeg", ".png"}]) if image_dir.exists() else 0
    label_files = sorted(label_dir.glob("*.txt")) if label_dir.exists() else []

    instances = Counter()
    images_per_class = Counter()
    bbox_stats = defaultdict(list)

    for label_path in label_files:
        present_in_image = set()
        for line in label_path.read_text(encoding="utf-8").splitlines():
            parts = line.strip().split()
            if len(parts) != 5:
                continue
            class_id = int(parts[0])
            class_name = class_map.get(class_id, str(class_id))
            x_center, y_center, width, height = map(float, parts[1:])
            instances[class_name] += 1
            present_in_image.add(class_name)
            bbox_stats[class_name].append(
                {
                    "x_center": x_center,
                    "y_center": y_center,
                    "width": width,
                    "height": height,
                    "area": width * height,
                }
            )
        for class_name in present_in_image:
            images_per_class[class_name] += 1

    return {
        "image_count": image_count,
        "label_count": len(label_files),
        "instances": instances,
        "images_per_class": images_per_class,
        "bbox_stats": bbox_stats,
    }


def mean(values):
    return sum(values) / len(values) if values else 0.0


def print_summary(split, summary, class_names):
    print(f"[{split}] images={summary['image_count']} labeled={summary['label_count']}")
    for class_name in class_names:
        samples = summary["bbox_stats"].get(class_name, [])
        print(
            "  - {name}: instances={inst} images={imgs} avg_area={area:.4f} avg_wh=({w:.4f}, {h:.4f}) avg_center=({cx:.4f}, {cy:.4f})".format(
                name=class_name,
                inst=summary["instances"].get(class_name, 0),
                imgs=summary["images_per_class"].get(class_name, 0),
                area=mean([sample["area"] for sample in samples]),
                w=mean([sample["width"] for sample in samples]),
                h=mean([sample["height"] for sample in samples]),
                cx=mean([sample["x_center"] for sample in samples]),
                cy=mean([sample["y_center"] for sample in samples]),
            )
        )


def print_warnings(train_summary, class_names):
    low_instance_classes = [
        class_name
        for class_name in class_names
        if train_summary["instances"].get(class_name, 0) < 50
    ]
    if low_instance_classes:
        print("")
        print("Warnings:")
        print(
            "  - Low training instances for: {}. For current-view confusion fixes, target 60-100 instances per class.".format(
                ", ".join(low_instance_classes)
            )
        )


def main():
    parser = argparse.ArgumentParser(description="Audit a YOLO dataset split/class distribution.")
    parser.add_argument(
        "--dataset-yaml",
        default="/home/duan/piper_ros2/src/piper_vision/config/tabletop_dataset.yaml",
        help="Path to the dataset YAML file.",
    )
    args = parser.parse_args()

    dataset_yaml = Path(args.dataset_yaml).expanduser().resolve()
    data, class_map = load_dataset_yaml(dataset_yaml)
    dataset_root = Path(data["path"]).expanduser().resolve()
    class_names = [class_map[idx] for idx in sorted(class_map.keys())]

    print(f"Dataset YAML: {dataset_yaml}")
    print(f"Dataset root: {dataset_root}")
    print(f"Classes: {', '.join(class_names)}")
    print("")

    train_summary = None
    for split in ("train", "val", "test"):
        summary = summarize_split(dataset_root, split, class_map)
        print_summary(split, summary, class_names)
        print("")
        if split == "train":
            train_summary = summary

    if train_summary is not None:
        print_warnings(train_summary, class_names)


if __name__ == "__main__":
    main()
