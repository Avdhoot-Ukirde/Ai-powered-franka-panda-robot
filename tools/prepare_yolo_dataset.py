from pathlib import Path
import random
import shutil
import yaml
import cv2
import numpy as np

ROOT = Path("dataset")
SOURCE = ROOT / "images" / "train"
OUT = ROOT / "yolo_seg"

CLASSES = ["red_box", "green_box", "blue_box"]

RANGES = {
    0: [((0,120,60),(8,255,255)), ((172,120,60),(180,255,255))],
    1: [((45,120,60),(80,255,255))],
    2: [((105,120,60),(130,255,255))]
}

images = sorted(SOURCE.glob("*.jpg"))
if len(images) < 10:
    raise RuntimeError(f"Only {len(images)} images found. Need at least 10.")

random.Random(42).shuffle(images)

split = max(1, int(len(images) * 0.8))
train_images = images[:split]
val_images = images[split:]

for folder in [
    OUT / "images/train", OUT / "images/val",
    OUT / "labels/train", OUT / "labels/val",
    OUT / "previews"
]:
    folder.mkdir(parents=True, exist_ok=True)

kernel = np.ones((3, 3), np.uint8)

def make_label(image_path, label_path, preview_path):
    image = cv2.imread(str(image_path))
    if image is None:
        raise RuntimeError(f"Cannot read {image_path}")

    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    height, width = image.shape[:2]
    preview = image.copy()
    lines = []
    detected = []

    for class_id, ranges in RANGES.items():
        mask = np.zeros((height, width), dtype=np.uint8)

        for lower, upper in ranges:
            mask |= cv2.inRange(
                hsv, np.array(lower, dtype=np.uint8),
                np.array(upper, dtype=np.uint8)
            )

        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        contours = [c for c in contours if cv2.contourArea(c) >= 80]
        if not contours:
            continue

        contour = max(contours, key=cv2.contourArea)
        perimeter = cv2.arcLength(contour, True)
        polygon = cv2.approxPolyDP(contour, 0.002 * perimeter, True)

        points = polygon.reshape(-1, 2)
        if len(points) < 3:
            points = contour.reshape(-1, 2)

        normalized = []
        for x, y in points:
            normalized.extend([
                max(0.0, min(1.0, float(x) / width)),
                max(0.0, min(1.0, float(y) / height))
            ])

        if len(normalized) < 6:
            continue

        lines.append(
            str(class_id) + " " +
            " ".join(f"{v:.6f}" for v in normalized)
        )

        color = [(0,0,255), (0,255,0), (255,0,0)][class_id]
        cv2.drawContours(preview, [contour], -1, color, 2)
        cv2.putText(
            preview, CLASSES[class_id],
            tuple(points[0]), cv2.FONT_HERSHEY_SIMPLEX,
            0.5, color, 2
        )
        detected.append(CLASSES[class_id])

    label_path.write_text("\n".join(lines) + ("\n" if lines else ""))
    cv2.imwrite(str(preview_path), preview)
    return detected

counts = {"train": 0, "val": 0}
missing = []

for split_name, group in [
    ("train", train_images), ("val", val_images)
]:
    for source in group:
        destination = OUT / "images" / split_name / source.name
        shutil.copy2(source, destination)

        label = OUT / "labels" / split_name / (source.stem + ".txt")
        preview = OUT / "previews" / (source.stem + ".jpg")

        detected = make_label(source, label, preview)
        counts[split_name] += len(detected)

        if len(detected) != 3:
            missing.append((source.name, detected))

config = {
    "path": str(OUT.resolve()),
    "train": "images/train",
    "val": "images/val",
    "names": {
        0: "red_box",
        1: "green_box",
        2: "blue_box"
    }
}

with open(OUT / "data.yaml", "w") as f:
    yaml.safe_dump(config, f, sort_keys=False)

print("\n========== DATASET CREATED ==========")
print("Total images:", len(images))
print("Training images:", len(train_images))
print("Validation images:", len(val_images))
print("Training object labels:", counts["train"])
print("Validation object labels:", counts["val"])
print("Images missing one or more colors:", len(missing))

for name, found in missing:
    print("CHECK:", name, "detected:", found)

print("\nDataset config:", OUT / "data.yaml")
print("Mask previews:", OUT / "previews/")
