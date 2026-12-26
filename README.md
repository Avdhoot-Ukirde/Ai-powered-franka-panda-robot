<div align="center">

# AI-Powered Franka Panda Robotic Manipulation
### YOLO-Based Visual Perception • 3D Object Localisation • Autonomous Pick-and-Place

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros)](https://docs.ros.org/en/jazzy/)
[![MoveIt 2](https://img.shields.io/badge/Motion_Planning-MoveIt_2-5C4EE5)](https://moveit.ros.org/)
[![Gazebo Harmonic](https://img.shields.io/badge/Simulation-Gazebo_Harmonic-orange)](https://gazebosim.org/)
[![YOLO](https://img.shields.io/badge/Vision-YOLO11n--seg-00FFFF)](https://docs.ultralytics.com/)
[![Python](https://img.shields.io/badge/Python-3.12-blue?logo=python)](https://www.python.org/)

**An integrated robotics simulation in which a 7-DoF Franka Emika Panda identifies coloured objects, estimates their 3D poses, plans collision-aware trajectories, and autonomously sorts them into a target crate.**

</div>

---

## Demonstration

<!-- Preserved from the original repository: same demonstration video asset. -->
https://github.com/user-attachments/assets/8f789570-0bba-4835-8808-e1d1e641c410

The robot sorts **red, green, and blue** objects using a perception-to-manipulation pipeline. A browser dashboard provides colour selection, live simulation video, annotated camera output, and execution status.

## Project Overview

This project extends a ROS 2 Franka Panda pick-and-place simulation with a deep-learning-based visual perception path. The system connects object segmentation to 3D localisation and autonomous manipulation.

### Key capabilities

- **Instance segmentation:** YOLO11n-seg detects red, green, and blue objects from the overhead camera.
- **3D localisation:** camera intrinsics and TF2 transforms are used to estimate object positions in the simulation world frame.
- **Orientation estimation:** object yaw is included in the published pose data.
- **Motion planning:** MoveIt 2 plans collision-aware arm trajectories around scene obstacles.
- **Manipulation:** the Panda executes approach, grasp, lift, transport, place, and retreat motions.
- **Execution feedback:** a ROS 2 status stream and dashboard report task progress and completed picks.
- **Detector fallback:** the original HSV/OpenCV detector remains available for comparison and fallback.

### System pipeline

```mermaid
flowchart LR
    A["Gazebo overhead camera"] --> B["ROS image stream"]
    B --> C["YOLO11n-seg detector"]
    C --> D["Segmentation masks + classes"]
    D --> E["Camera geometry + TF2"]
    E --> F["3D object pose<br/>x, y, z, yaw"]
    F --> G["/color_coordinates"]
    H["Web dashboard / target selection"] --> I["Pick-and-place coordinator"]
    G --> I
    I --> J["MoveIt 2 planning scene"]
    J --> K["Collision-aware trajectory"]
    K --> L["ros2_control"]
    L --> M["Franka Panda + gripper"]
    M --> N["Gazebo simulation"]
    N --> A
    I --> O["/pick_place/status"]
    O --> H
```

## Technology Stack

| Layer | Technologies |
|---|---|
| Robotics middleware | ROS 2 Jazzy |
| Robot | Franka Emika Panda, 7 DoF, parallel gripper |
| Simulation | Gazebo Harmonic |
| Motion planning | MoveIt 2, OMPL, pymoveit2 |
| Robot control | ros2_control, joint trajectory controllers |
| Visual perception | YOLO11n-seg, Ultralytics, OpenCV |
| Geometry and transforms | Camera intrinsics, TF2, `cv_bridge` |
| Runtime | Docker, Ubuntu-based ROS 2 environment |
| Operator interface | Python web dashboard |

## Repository Structure

```text
.
├── models/
│   └── best.pt                    # Trained YOLO segmentation weights
├── src/
│   ├── panda_bringup/             # Integrated simulation launch
│   ├── panda_controller/          # ros2_control configuration
│   ├── panda_description/         # Panda URDF/Xacro and Gazebo world
│   ├── panda_moveit/              # MoveIt 2 configuration
│   ├── panda_pick_place/          # Manipulation coordinator and dashboard
│   ├── panda_vision/
│   │   ├── panda_vision/
│   │   │   ├── color_detector.py  # HSV/OpenCV detector
│   │   │   └── yolo_detector.py   # YOLO segmentation detector
│   │   └── setup.py
│   └── pymoveit2/                 # Python MoveIt 2 interface
├── .devcontainer/                 # Development container configuration
├── .venv-yolo/                    # Local YOLO runtime environment (not committed)
└── README.md
```

> The trained weights are expected at `models/best.pt` inside the development container. The Python virtual environment is a local runtime dependency and should not be committed to Git.

## How the System Works

### 1. Visual perception

The overhead camera publishes images to `/camera/image_raw`. The YOLO detector performs instance segmentation and identifies the three target classes:

- `red_box`
- `green_box`
- `blue_box`

The detector publishes an annotated image to `/yolo_detector/debug_image` and object pose estimates to `/color_coordinates`.

### 2. 3D object localisation

The detector combines image-space detections with camera calibration and TF2 transforms to estimate object positions in the `world` frame. The pick-and-place coordinator consumes a compact message format:

```text
R,x,y,z,yaw
G,x,y,z,yaw
B,x,y,z,yaw
```

The values represent the estimated world-frame position and yaw for each detected colour. The target plane and object geometry are configured in the detector.

### 3. Motion planning and manipulation

When a target colour is selected, the manipulation node uses the detected pose and MoveIt 2 to plan the robot motion. The task sequence includes:

1. Move to a pre-grasp pose.
2. Descend toward the object.
3. Close the gripper.
4. Lift the object clear of the table.
5. Transport it to the crate.
6. Place and release the object.
7. Return to the ready pose.
8. Verify that the object has left the table and update task state.

The planning scene represents the environment so the motion planner can account for obstacles and collision geometry.

### 4. Operator dashboard

Open `http://localhost:8765` after launching the simulation. The dashboard provides:

- Robot scene camera stream.
- Overhead camera view with detector annotations.
- Red, green, and blue target selection.
- Current task state and completed-object list.

The dashboard subscribes to the active detector's debug image topic. The HSV and YOLO debug topics are both supported.

## Model Training and Evaluation

The YOLO11n-seg model was trained on a small custom dataset created for the three simulated object classes. The initial segmentation labels were generated using HSV colour thresholds.

| Dataset / metric | Result |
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

**Interpretation:** these results demonstrate that the model learned the intended simulated colour/object appearance in this small validation set. They do not establish robust performance under broad real-world variation. The labels were generated from HSV thresholds, and the validation set is small; further independently labelled data would be required for a generalisation claim.

Additional model notes and limitations are documented in [`docs/MODEL_CARD.md`](docs/MODEL_CARD.md).

## Environment and Setup

The project was developed in a Docker-based ROS 2 Jazzy environment. The working container used during development was named `panda-dev`, with the workspace mounted at `/workspaces/franka-panda-robot`.

### 1. Start the development container

On the host:

```bash
cd ~/robotics_projects/franka-color-sorting-robot
docker start -ai panda-dev
```

If the container is already running, open another terminal:

```bash
docker exec -it panda-dev bash
```

### 2. Source ROS 2 and the workspace

Inside the container:

```bash
cd /workspaces/franka-panda-robot
source /opt/ros/jazzy/setup.bash
```

### 3. Build the ROS 2 workspace

```bash
colcon build --symlink-install
source install/setup.bash
```

For a focused rebuild after changing the vision, bringup, or dashboard packages:

```bash
colcon build --packages-select panda_vision panda_bringup panda_pick_place --symlink-install
source install/setup.bash
```

### 4. Run with YOLO perception

```bash
ros2 launch panda_bringup simulated_robot.launch.py vision:=yolo
```

The YOLO runtime uses the project virtual environment and the weights file at:

```text
/workspaces/franka-panda-robot/.venv-yolo/bin/python
/workspaces/franka-panda-robot/models/best.pt
```

Open **http://localhost:8765** in a browser.

### 5. Run with the HSV detector

For the original colour-segmentation pipeline:

```bash
ros2 launch panda_bringup simulated_robot.launch.py vision:=hsv
```

> Run only one Gazebo simulation at a time. Stop the active launch with `Ctrl+C` before starting another instance.

## Useful ROS 2 Commands

Select an object from a terminal:

```bash
ros2 topic pub --once /target_color std_msgs/msg/String "{data: green}"
```

Inspect detected object poses:

```bash
ros2 topic echo /color_coordinates
```

Monitor manipulation progress:

```bash
ros2 topic echo /pick_place/status
```

Inspect the YOLO annotated image stream:

```bash
ros2 topic hz /yolo_detector/debug_image
```

Inspect the camera input:

```bash
ros2 topic hz /camera/image_raw
```

## ROS 2 Interfaces

| Interface | Type | Purpose |
|---|---|---|
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Overhead camera input |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Camera calibration |
| `/color_coordinates` | `std_msgs/msg/String` | Estimated colour-object poses |
| `/yolo_detector/debug_image` | `sensor_msgs/msg/Image` | YOLO annotated image |
| `/color_detector/debug_image` | `sensor_msgs/msg/Image` | HSV annotated image |
| `/target_color` | `std_msgs/msg/String` | Requested object colour |
| `/pick_place/status` | `std_msgs/msg/String` | JSON task state and progress |
| `/scene_camera/image` | `sensor_msgs/msg/Image` | Robot scene camera stream |

## Verified Functional Outcome

The integrated simulation completed pick-and-place operations for the red, green, and blue objects. The green-object run produced the following state progression:

```text
Carrying the green box to the crate
Placing the green box in the crate
Returning to the ready pose
Checking that the green box left the table
The green box was dropped into the crate
Ready. Select a colour to pick.
```

The task status recorded the selected object in the completed `picked` list and returned to `idle`.

## Engineering Notes and Limitations

- This is a **simulation-based prototype**, not a deployment on a physical Franka robot.
- The YOLO training set is small (24 images) and its labels were derived from HSV thresholding.
- Reported validation metrics are based on only five validation images and 15 objects.
- Camera geometry, target-plane height, object dimensions, and TF availability affect localisation accuracy.
- CPU inference was used; throughput can vary with simulation load and image processing.
- Real-world deployment would require independently labelled camera data, calibration validation, grasp robustness testing, safety validation, and hardware commissioning.

## Future Engineering Work

- Expand and independently annotate the segmentation dataset.
- Evaluate localisation error against known world-frame object poses.
- Add grasp-success metrics and repeated-trial statistics.
- Test robustness to lighting, occlusion, object rotation, and camera noise.
- Port the validated perception and manipulation pipeline to physical hardware with appropriate safety procedures.

## Acknowledgements

This project builds on the ROS 2 Franka Panda colour pick-and-place reference implementation by [yashwanth-1341](https://github.com/yashwanth-1341/franka-color-sorting-robot). The YOLO-based perception integration, model training workflow, detector selection, and associated project updates are documented here as extensions to that base.

---

<div align="center">

**Robotics • Computer Vision • Motion Planning • Autonomous Manipulation**

</div>
