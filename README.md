<div align="center">

# AI-Powered Franka Panda
### Vision-Guided 3D Object Localisation & Autonomous Pick-and-Place

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros)](https://docs.ros.org/en/jazzy/)
[![MoveIt 2](https://img.shields.io/badge/Motion_Planning-MoveIt_2-5C4EE5)](https://moveit.ros.org/)
[![Gazebo Harmonic](https://img.shields.io/badge/Simulation-Gazebo_Harmonic-orange)](https://gazebosim.org/)
[![YOLO11](https://img.shields.io/badge/Computer_Vision-YOLO11n--seg-00A6A6)](https://docs.ultralytics.com/)
[![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python)](https://www.python.org/)

**A simulation-first robotic manipulation system that connects deep-learning-based object segmentation with 3D localisation, motion planning, and a 7-DoF Franka Emika Panda arm.**

[System Architecture](#system-architecture) · [How It Works](#how-it-works) · [Model Evaluation](#model-evaluation) · [Run the Project](#run-the-project)

</div>

---

## At a Glance

| Component | Implementation |
|---|---|
| Robot platform | Franka Emika Panda, 7 DoF |
| Perception | YOLO11n instance segmentation |
| Localisation | Camera calibration + TF2 transforms |
| Manipulation | MoveIt 2 + pymoveit2 |
| Control | ros2_control + trajectory controllers |
| Simulation | Gazebo Harmonic |
| Middleware | ROS 2 Jazzy |
| Runtime | Docker-based development environment |

**Project outcome:** the integrated simulation completed pick-and-place runs for red, green, and blue objects. This is a software and simulation project; it has not been commissioned on a physical Franka robot.

## System Architecture

The diagram below is an original project visual created for this repository.

<p align="center">
  <img src="assets/system-architecture.svg" alt="Original architecture diagram showing the Franka Panda perception-to-manipulation pipeline" width="100%">
</p>

## What Makes This Project Interesting

This project is not only an object detector. It explores the engineering interfaces required to turn a camera observation into a robot action:

- **Perception:** segment red, green, and blue objects with a custom-trained YOLO11n-seg model.
- **Pose estimation:** combine image detections, camera intrinsics, and TF2 to estimate object positions in the simulation world frame.
- **Task coordination:** pass the selected target and estimated pose into a ROS 2 pick-and-place workflow.
- **Motion planning:** use MoveIt 2 and a planning scene to generate collision-aware arm motion.
- **Execution:** coordinate arm trajectories and gripper commands through ros2_control.
- **Observability:** inspect annotated detections, ROS topics, task status, and a browser dashboard.

The vision package also retains an HSV/OpenCV detector, allowing the system to be launched with either the YOLO or HSV perception path.

## How It Works

### 1. Camera input and object segmentation

The overhead Gazebo camera publishes images on `/camera/image_raw`. The YOLO node segments the target objects into three classes:

- `red_box`
- `green_box`
- `blue_box`

The detector publishes an annotated image on `/yolo_detector/debug_image`.

### 2. 3D localisation

The detector uses camera calibration and TF2 transforms to convert image-space detections into estimated positions in the simulation `world` frame. Object position and yaw are passed through `/color_coordinates` in the project's compact string format:

```text
R,x,y,z,yaw
G,x,y,z,yaw
B,x,y,z,yaw
```

The localisation depends on the configured camera geometry and target-plane assumptions. It should not be interpreted as a general-purpose depth-estimation system.

### 3. Pick-and-place planning

After a target colour is selected, the coordinator consumes the corresponding object pose and executes the manipulation sequence:

1. Move to a pre-grasp pose.
2. Approach the object.
3. Close the gripper.
4. Lift the object.
5. Move to the destination crate.
6. Release the object.
7. Return to the ready pose.
8. Update the task status.

MoveIt 2 plans the arm motion using the configured robot model and planning scene.

### 4. Monitoring

The browser dashboard is available at `http://localhost:8765` after launch. It provides the simulation camera, annotated perception output, target selection, and task progress.

## Model Evaluation

The YOLO11n-seg model was trained on a small dataset generated for the simulated scene. Initial segmentation labels were produced using HSV colour thresholds.

| Metric | Result |
|---|---:|
| Total images | 24 |
| Training images | 19 |
| Validation images | 5 |
| Validation objects | 15 |
| Precision | 0.962 |
| Recall | 1.000 |
| mAP@50 | 1.000 |
| mAP@50–95 | 0.809 |
| Approx. CPU prediction time | 18.5 ms/image |

**How to interpret these results:** they indicate strong performance on this small, scene-specific validation set. They do not demonstrate robust generalisation to new environments. The labels were initially generated from HSV thresholds, and the validation set contains only five images. Independent annotation and a larger, more varied evaluation set are necessary for stronger conclusions.

See [the model card](docs/MODEL_CARD.md) for additional details and limitations.

## Repository Layout

```text
.
├── assets/
│   └── system-architecture.svg       # Original project architecture visual
├── dataset/
│   ├── baseline/                     # Captured baseline frames
│   ├── images/                       # Source dataset images
│   ├── scenes/                       # Scene metadata
│   └── yolo_seg/                     # YOLO train/validation data and labels
├── docs/
│   └── MODEL_CARD.md                 # Model details and limitations
├── models/
│   └── best.pt                       # Trained segmentation weights
├── src/
│   ├── panda_bringup/                # Integrated simulation launch
│   ├── panda_controller/             # ros2_control configuration
│   ├── panda_description/            # Robot description and Gazebo world
│   ├── panda_moveit/                 # MoveIt 2 configuration
│   ├── panda_pick_place/              # Task coordination and dashboard
│   ├── panda_vision/                 # HSV and YOLO perception nodes
│   └── pymoveit2/                    # Python MoveIt 2 interface
├── tools/                            # Dataset capture and preparation scripts
├── DOCUMENTATION.md
└── README.md
```

The local YOLO virtual environment and generated training run outputs are intentionally excluded from version control. Install dependencies in the development environment rather than copying a local virtual environment.

## Run the Project

The project was developed in a Docker-based ROS 2 Jazzy environment. The commands below assume the development container is named `panda-dev` and the workspace is mounted at `/workspaces/franka-panda-robot`.

### 1. Start the container

On the Ubuntu host:

```bash
cd ~/robotics_projects/franka-color-sorting-robot
docker start -ai panda-dev
```

If the container is already running, open another host terminal:

```bash
docker exec -it panda-dev bash
```

### 2. Source ROS 2

Inside the container:

```bash
cd /workspaces/franka-panda-robot
source /opt/ros/jazzy/setup.bash
```

### 3. Build the workspace

```bash
colcon build --symlink-install
source install/setup.bash
```

For a focused rebuild:

```bash
colcon build --packages-select panda_vision panda_bringup panda_pick_place --symlink-install
source install/setup.bash
```

### 4. Launch with YOLO perception

```bash
ros2 launch panda_bringup simulated_robot.launch.py vision:=yolo
```

The YOLO runtime expects the environment and weights at:

```text
/workspaces/franka-panda-robot/.venv-yolo/bin/python
/workspaces/franka-panda-robot/models/best.pt
```

Open [http://localhost:8765](http://localhost:8765) to view the dashboard.

### 5. Launch with HSV perception

To use the HSV/OpenCV detector instead:

```bash
ros2 launch panda_bringup simulated_robot.launch.py vision:=hsv
```

Run only one Gazebo simulation instance at a time. Stop the active launch with `Ctrl+C` before starting another.

## Useful ROS 2 Commands

Select a target:

```bash
ros2 topic pub --once /target_color std_msgs/msg/String "{data: green}"
```

Inspect estimated object poses:

```bash
ros2 topic echo /color_coordinates
```

Monitor manipulation progress:

```bash
ros2 topic echo /pick_place/status
```

Check the annotated YOLO stream:

```bash
ros2 topic hz /yolo_detector/debug_image
```

Check the camera stream:

```bash
ros2 topic hz /camera/image_raw
```

## ROS 2 Interfaces

| Interface | Type | Purpose |
|---|---|---|
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Overhead camera input |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Camera calibration |
| `/color_coordinates` | `std_msgs/msg/String` | Estimated object positions and yaw |
| `/yolo_detector/debug_image` | `sensor_msgs/msg/Image` | YOLO annotated image |
| `/color_detector/debug_image` | `sensor_msgs/msg/Image` | HSV annotated image |
| `/target_color` | `std_msgs/msg/String` | Requested object colour |
| `/pick_place/status` | `std_msgs/msg/String` | Task state and progress |
| `/scene_camera/image` | `sensor_msgs/msg/Image` | Robot scene camera stream |

## Validation in Simulation

The integrated simulation completed pick-and-place operations for the red, green, and blue objects. During the green-object run, the status stream reported the object being carried to the crate, placed, and the robot returning to its ready pose. The task then reported the green object as picked and returned to the idle state.

This confirms a successful end-to-end run in the configured simulation. It is not a statistical reliability study: repeated-trial success rate, grasp robustness, and localisation error have not yet been quantified.

## Current Limitations

- Simulation only; no physical robot deployment or hardware validation.
- Small training dataset: 24 images, with only five validation images.
- Initial labels generated using HSV thresholding.
- Localisation depends on camera calibration, target-plane height, object geometry, and valid TF transforms.
- CPU inference time varies with system and simulation load.
- No reported repeated-trial success rate or quantitative grasp-success metric.

## Next Engineering Steps

- Capture a larger dataset across object positions, rotations, lighting conditions, and occlusions.
- Independently annotate a held-out evaluation set.
- Measure 3D localisation error against known simulation ground truth.
- Record repeated pick-and-place trials and calculate success rate.
- Evaluate failure recovery and grasp robustness.
- Only after simulation validation, investigate hardware deployment with appropriate safety procedures.

## Acknowledgements

The initial simulation foundation was informed by the [Franka colour-sorting reference repository](https://github.com/yashwanth-1341/franka-color-sorting-robot). This repository documents the YOLO-based perception integration, custom dataset workflow, trained model, and project-specific changes as extensions to that foundation.

---

<div align="center">

**Perception · Localisation · Motion Planning · Manipulation**

Built as a robotics engineering portfolio project by **Avdhoot Ukirde**.

</div>
