#!/usr/bin/env python3

import argparse
import time
from pathlib import Path

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class DatasetCapture(Node):
    def __init__(self, output_dir, interval, max_images, topic):
        super().__init__("dataset_capture")

        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)

        self.interval = interval
        self.max_images = max_images
        self.topic = topic

        self.bridge = CvBridge()
        self.image_count = 0
        self.last_save_time = 0.0

        self.subscription = self.create_subscription(
            Image,
            self.topic,
            self.image_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info(f"Listening on: {self.topic}")
        self.get_logger().info(f"Saving images to: {self.output_dir}")
        self.get_logger().info(f"Capture interval: {self.interval} seconds")
        self.get_logger().info(
            f"Maximum images: {self.max_images if self.max_images > 0 else 'unlimited'}"
        )

    def image_callback(self, msg):
        if self.max_images > 0 and self.image_count >= self.max_images:
            return

        now = time.monotonic()

        if now - self.last_save_time < self.interval:
            return

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

            filename = f"frame_{self.image_count:05d}.jpg"
            filepath = self.output_dir / filename

            if cv2.imwrite(str(filepath), frame):
                self.image_count += 1
                self.last_save_time = now
                self.get_logger().info(
                    f"Saved {filepath} ({self.image_count} images)"
                )

            if self.max_images > 0 and self.image_count >= self.max_images:
                self.get_logger().info("Capture limit reached. Stopping.")
                rclpy.shutdown()

        except Exception as error:
            self.get_logger().error(f"Image capture failed: {error}")


def main():
    parser = argparse.ArgumentParser(description="Capture Gazebo camera images")
    parser.add_argument("--output", default="dataset/images/train")
    parser.add_argument("--interval", type=float, default=1.0)
    parser.add_argument("--max-images", type=int, default=20)
    parser.add_argument("--topic", default="/camera/image_raw")
    args = parser.parse_args()

    if args.interval <= 0:
        parser.error("--interval must be greater than zero")

    if args.max_images < 0:
        parser.error("--max-images cannot be negative")

    rclpy.init()

    node = DatasetCapture(
        args.output,
        args.interval,
        args.max_images,
        args.topic
    )

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        node.destroy_node()
        print(f"\nCapture finished. Saved {node.image_count} images.")


if __name__ == "__main__":
    main()
