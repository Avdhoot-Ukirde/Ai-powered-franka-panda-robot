#!/usr/bin/env python3

import math
import os

import cv2
import numpy as np
import rclpy
import torch
from ultralytics import YOLO

from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


CLASS_TO_COLOR = {
    "red_box": "R",
    "green_box": "G",
    "blue_box": "B",
}

DRAW_COLORS = {
    "R": (0, 0, 255),
    "G": (0, 255, 0),
    "B": (255, 0, 0),
}


def quaternion_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


class YoloDetector(Node):

    def __init__(self):
        super().__init__("yolo_detector")

        self.declare_parameter("world_frame", "world")
        self.declare_parameter("target_plane_z", 0.4457)
        self.declare_parameter("box_height", 0.08)
        self.declare_parameter("publish_rate", 2.0)

        self.declare_parameter(
            "model_path",
            "/workspaces/franka-panda-robot/models/best.pt"
        )
        self.declare_parameter("confidence", 0.40)
        self.declare_parameter("iou", 0.50)
        self.declare_parameter("imgsz", 640)
        self.declare_parameter("device", "cpu")

        self.world_frame = self.get_parameter("world_frame").value
        self.plane_z = float(self.get_parameter("target_plane_z").value)
        self.box_height = float(self.get_parameter("box_height").value)

        self.model_path = self.get_parameter("model_path").value
        self.confidence = float(self.get_parameter("confidence").value)
        self.iou = float(self.get_parameter("iou").value)
        self.imgsz = int(self.get_parameter("imgsz").value)
        self.device = self.get_parameter("device").value

        if not os.path.isfile(self.model_path):
            raise FileNotFoundError(
                f"YOLO model not found: {self.model_path}"
            )

        self.get_logger().info(f"Loading YOLO model: {self.model_path}")
        self.model = YOLO(self.model_path)

        self.get_logger().info(
            f"YOLO model loaded. Device: {self.device}, "
            f"CUDA available: {torch.cuda.is_available()}"
        )

        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.camera_matrix = None
        self.latest_image = None

        self.create_subscription(
            CameraInfo,
            "/camera/camera_info",
            self.info_callback,
            10
        )

        self.create_subscription(
            Image,
            "/camera/image_raw",
            self.image_callback,
            10
        )

        self.coords_pub = self.create_publisher(
            String,
            "/color_coordinates",
            10
        )

        self.debug_pub = self.create_publisher(
            Image,
            "/yolo_detector/debug_image",
            10
        )

        period = 1.0 / float(self.get_parameter("publish_rate").value)
        self.create_timer(period, self.process)

        self.get_logger().info(
            "YOLO segmentation detector started; waiting for camera data."
        )

    def info_callback(self, msg):
        self.camera_matrix = np.array(
            msg.k, dtype=float
        ).reshape(3, 3)

    def image_callback(self, msg):
        self.latest_image = msg

    def pixel_to_world(self, u, v, rotation, origin):
        fx = self.camera_matrix[0, 0]
        fy = self.camera_matrix[1, 1]
        cx = self.camera_matrix[0, 2]
        cy = self.camera_matrix[1, 2]

        ray = rotation @ np.array([
            (u - cx) / fx,
            (v - cy) / fy,
            1.0
        ])

        if abs(ray[2]) < 1e-6:
            return None

        t = (self.plane_z - origin[2]) / ray[2]
        return origin + t * ray

    def top_face_pose(self, contour, rotation, origin):
        points = [
            self.pixel_to_world(u, v, rotation, origin)
            for u, v in contour.reshape(-1, 2)
        ]

        points = np.array([
            p[:2] for p in points if p is not None
        ])

        if len(points) < 3:
            return None

        nadir = origin[:2]
        radial = points.mean(axis=0) - nadir
        r = np.linalg.norm(radial)

        if r < 1e-3:
            return None

        e = radial / r
        h_cam = origin[2] - self.plane_z
        k = h_cam / (h_cam + self.box_height)

        if k <= 0:
            return None

        along = (points - nadir) @ e
        center_along = (along.max() + along.min() / k) / 2

        n = np.array([-e[1], e[0]])
        center_perp = ((points - nadir) @ n).mean()

        center = (
            nadir
            + center_along * e
            + center_perp * n
        )

        polygon = cv2.approxPolyDP(
            contour, 2.0, True
        ).reshape(-1, 2)

        corners = [
            self.pixel_to_world(u, v, rotation, origin)
            for u, v in polygon
        ]

        corners = np.array([
            p[:2] for p in corners if p is not None
        ])

        if len(corners) < 3:
            return None

        corner_along = (corners - nadir) @ e
        segments = np.roll(corners, -1, axis=0) - corners

        segments = segments[
            (corner_along + np.roll(corner_along, -1)) / 2
            > center_along
        ]

        if len(segments) == 0:
            return None

        angles = np.arctan2(
            segments[:, 1], segments[:, 0]
        )
        weights = np.linalg.norm(segments, axis=1)

        yaw = math.atan2(
            (weights * np.sin(4 * angles)).sum(),
            (weights * np.cos(4 * angles)).sum()
        ) / 4

        return center, yaw

    def process(self):
        if self.latest_image is None or self.camera_matrix is None:
            return

        msg = self.latest_image

        try:
            tf = self.tf_buffer.lookup_transform(
                self.world_frame,
                msg.header.frame_id,
                Time()
            )
        except TransformException as exc:
            self.get_logger().warning(
                f"Waiting for camera transform: {exc}",
                throttle_duration_sec=5.0
            )
            return

        rotation = quaternion_to_matrix(
            tf.transform.rotation
        )

        t = tf.transform.translation
        origin = np.array([t.x, t.y, t.z])

        try:
            image = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding="bgr8"
            )

            results = self.model.predict(
                source=image,
                conf=self.confidence,
                iou=self.iou,
                imgsz=self.imgsz,
                device=self.device,
                verbose=False,
                retina_masks=True
            )

        except Exception as exc:
            self.get_logger().error(
                f"YOLO inference failed: {exc}",
                throttle_duration_sec=5.0
            )
            return

        debug = image.copy()
        result = results[0]

        if result.masks is None or result.boxes is None:
            debug_msg = self.bridge.cv2_to_imgmsg(
                debug, encoding="bgr8"
            )
            debug_msg.header = msg.header
            self.debug_pub.publish(debug_msg)
            return

        candidates = {}

        for index, polygon in enumerate(result.masks.xy):
            if len(polygon) < 3:
                continue

            class_id = int(result.boxes.cls[index].item())
            class_name = str(
                result.names[class_id]
            ).lower().strip()

            color_id = CLASS_TO_COLOR.get(class_name)

            if color_id is None:
                continue

            confidence = float(
                result.boxes.conf[index].item()
            )

            contour = np.array(
                polygon, dtype=np.int32
            ).reshape(-1, 1, 2)

            area = cv2.contourArea(contour)

            if area < 80:
                continue

            # Keep the largest valid detection for each colour.
            if (
                color_id not in candidates
                or area > candidates[color_id]["area"]
            ):
                candidates[color_id] = {
                    "contour": contour,
                    "area": area,
                    "confidence": confidence,
                }

        for color_id, detection in candidates.items():
            contour = detection["contour"]

            moments = cv2.moments(contour)
            if moments["m00"] == 0:
                continue

            u = int(moments["m10"] / moments["m00"])
            v = int(moments["m01"] / moments["m00"])

            pose = self.top_face_pose(
                contour, rotation, origin
            )

            if pose is None:
                continue

            center_xy, yaw = pose
            x, y = center_xy
            z = self.plane_z

            self.coords_pub.publish(
                String(
                    data=(
                        f"{color_id},"
                        f"{x:.4f},{y:.4f},{z:.4f},{yaw:.4f}"
                    )
                )
            )

            draw_color = DRAW_COLORS[color_id]

            overlay = debug.copy()
            cv2.fillPoly(overlay, [contour], draw_color)
            debug = cv2.addWeighted(
                overlay, 0.20, debug, 0.80, 0
            )

            cv2.drawContours(
                debug, [contour], -1, draw_color, 2
            )

            cv2.circle(
                debug, (u, v), 4, (255, 255, 255), -1
            )

            label = (
                f"{color_id} "
                f"{detection['confidence']:.2f} "
                f"({x:.2f}, {y:.2f})"
            )

            cv2.putText(
                debug,
                label,
                (u + 8, v - 8),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (255, 255, 255),
                1,
                cv2.LINE_AA
            )

        debug_msg = self.bridge.cv2_to_imgmsg(
            debug, encoding="bgr8"
        )
        debug_msg.header = msg.header
        self.debug_pub.publish(debug_msg)


def main():
    rclpy.init()
    node = None

    try:
        node = YoloDetector()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print(f"YOLO detector stopped: {exc}")
        raise
    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
