# Technical Documentation: YOLO-Enabled Franka Panda Manipulation

This document supplements the repository README with the engineering flow and the practical runtime interfaces.

## 1. System architecture

The project is organised into ROS 2 packages:

| Package | Responsibility |
|---|---|
| `panda_description` | Franka Panda robot description, camera, table and Gazebo world |
| `panda_controller` | ros2_control configuration and controller startup |
| `panda_moveit` | MoveIt 2 planning configuration and `move_group` |
| `panda_vision` | HSV and YOLO visual detectors |
| `panda_pick_place` | Pick-and-place orchestration, scene management and dashboard |
| `panda_bringup` | Integrated simulation launch |
| `pymoveit2` | Python interface used to command MoveIt 2 |

## 2. Perception data flow

1. Gazebo publishes the overhead camera image to `/camera/image_raw`.
2. The selected detector processes the image.
3. YOLO mode performs instance segmentation for `red_box`, `green_box`, and `blue_box`.
4. Camera intrinsics and TF2 are used to map image detections into the simulation `world` frame.
5. The detector publishes `R/G/B,x,y,z,yaw` records to `/color_coordinates`.
6. The pick-and-place coordinator uses the selected colour's latest pose to plan manipulation.

The original HSV detector remains available through `vision:=hsv`. The YOLO detector is selected with `vision:=yolo`.

## 3. Manipulation flow

The pick-and-place coordinator executes a staged manipulation sequence:

- target selection and pose acquisition
- pre-grasp approach
- Cartesian descent
- gripper closure
- lift
- transport to the crate
- placement and release
- return to ready pose
- placement verification and status update

MoveIt 2 handles arm motion planning, while ros2_control executes the planned joint trajectories in Gazebo.

## 4. Runtime commands

Start the container and enter the workspace:

```bash
docker start -ai panda-dev
cd /workspaces/franka-panda-robot
source /opt/ros/jazzy/setup.bash
```

Build the workspace:

```bash
colcon build --symlink-install
source install/setup.bash
```

Launch YOLO mode:

```bash
ros2 launch panda_bringup simulated_robot.launch.py vision:=yolo
```

Launch HSV mode:

```bash
ros2 launch panda_bringup simulated_robot.launch.py vision:=hsv
```

Select an object:

```bash
ros2 topic pub --once /target_color std_msgs/msg/String "{data: green}"
```

Inspect perception and task state:

```bash
ros2 topic echo /color_coordinates
ros2 topic echo /pick_place/status
```

Dashboard: `http://localhost:8765`

## 5. Topic contract

| Topic | Message | Description |
|---|---|---|
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Overhead camera image |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Intrinsic camera calibration |
| `/color_coordinates` | `std_msgs/msg/String` | Colour code, XYZ position, yaw |
| `/yolo_detector/debug_image` | `sensor_msgs/msg/Image` | YOLO overlay |
| `/color_detector/debug_image` | `sensor_msgs/msg/Image` | HSV overlay |
| `/target_color` | `std_msgs/msg/String` | Pick request |
| `/pick_place/status` | `std_msgs/msg/String` | JSON status payload |
| `/scene_camera/image` | `sensor_msgs/msg/Image` | Dashboard scene video |

## 6. Model evaluation caveat

The YOLO11n-seg model was trained on 24 images (19 train, 5 validation), with HSV-generated pseudo-labels. The recorded metrics were precision 0.962, recall 1.000, mAP@50 1.000, and mAP@50–95 0.809 on a validation set of five images and 15 objects. These results are useful as a small-sample project benchmark only; they do not establish generalisation to real-world environments.

See [`MODEL_CARD.md`](MODEL_CARD.md) for the model-specific limitations.
