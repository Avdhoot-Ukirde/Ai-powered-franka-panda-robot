# YOLO11n-seg Model Card

## Model purpose

This model detects and segments three coloured object categories in the simulated Franka Panda pick-and-place environment:

- `red_box`
- `green_box`
- `blue_box`

It is intended for the overhead-camera perception component of this project. It is not a general-purpose object detector.

## Model and runtime

- Architecture: YOLO11n segmentation (`YOLO11n-seg`)
- Framework: Ultralytics
- Runtime: PyTorch CPU
- Weights path in the development container: `models/best.pt`
- Detector node: `panda_vision/yolo_detector.py`
- Input topic: `/camera/image_raw`
- Annotated output: `/yolo_detector/debug_image`
- Pose output: `/color_coordinates`

## Dataset

The training dataset contains 24 images:

| Split | Images |
|---|---:|
| Train | 19 |
| Validation | 5 |
| Total | 24 |

The three object classes were labelled using HSV colour-threshold pseudo-labels. Consequently, the model was trained to reproduce a colour-segmentation labelling process in the simulated scene.

## Reported validation results

| Metric | Value |
|---|---:|
| Precision | 0.962 |
| Recall | 1.000 |
| mAP@50 | 1.000 |
| mAP@50–95 | 0.809 |
| Validation images | 5 |
| Validation objects | 15 |

Approximate CPU prediction time observed during development: 18.5 ms/image. Runtime depends on input size, hardware, and simulation load.

## Important limitations

1. The validation sample is very small.
2. Pseudo-labels are generated from HSV thresholds; they are not independent human annotations.
3. Metrics should not be interpreted as evidence of broad generalisation.
4. Performance outside the simulated environment is not established.
5. Lighting, shadows, occlusion, camera calibration, object geometry, and TF timing can affect perception and localisation.

## Appropriate claims

Appropriate: "A YOLO11n-seg model was trained and integrated into a ROS 2 simulation to segment three coloured objects and provide detections for 3D localisation."

Avoid claiming: "Production-grade object detection", "robust real-world generalisation", or "perfect detection accuracy".
