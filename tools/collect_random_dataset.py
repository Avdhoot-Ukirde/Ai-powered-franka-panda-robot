#!/usr/bin/env python3

import argparse
import csv
import json
import time
from pathlib import Path

import cv2
import rclpy

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    DurabilityPolicy,
    qos_profile_sensor_data,
)

from std_msgs.msg import String
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class RandomDatasetCollector(Node):

    def __init__(self, output_dir):
        super().__init__("random_dataset_collector")

        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)

        self.bridge = CvBridge()

        self.latest_frame = None
        self.latest_image_time = 0.0

        self.status = None
        self.status_time = 0.0
        self.status_sequence = 0

        # Match the simulation's TRANSIENT_LOCAL status publisher.
        status_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.status_sub = self.create_subscription(
            String,
            "/pick_place/status",
            self.status_callback,
            status_qos
        )

        self.image_sub = self.create_subscription(
            Image,
            "/camera/image_raw",
            self.image_callback,
            qos_profile_sensor_data
        )

        self.layout_pub = self.create_publisher(
            String,
            "/pick_place/new_layout",
            10
        )

        self.get_logger().info("Dataset collector initialized.")

    def status_callback(self, msg):
        try:
            self.status = json.loads(msg.data)
            self.status_time = time.monotonic()
            self.status_sequence += 1
        except json.JSONDecodeError:
            self.get_logger().warning("Invalid status JSON received.")

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding="bgr8"
            )

            self.latest_frame = frame.copy()
            self.latest_image_time = time.monotonic()

        except Exception as error:
            self.get_logger().error(f"Image conversion failed: {error}")

    def spin_wait(self, condition, timeout, description):
        start = time.monotonic()

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)

            if condition():
                return True

            if time.monotonic() - start > timeout:
                self.get_logger().error(
                    f"Timeout while waiting for: {description}"
                )
                return False

        return False

    def wait_for_initial_idle(self):
        self.get_logger().info(
            "Waiting for the robot to finish startup..."
        )

        return self.spin_wait(
            lambda: (
                self.status is not None
                and self.status.get("state") == "idle"
            ),
            180,
            "initial robot idle state"
        )

    def request_new_layout(self):
        previous_sequence = self.status_sequence

        self.layout_pub.publish(String(data=""))

        self.get_logger().info("Requested a new random layout.")

        # First wait for a NEW busy status.
        saw_busy = self.spin_wait(
            lambda: (
                self.status_sequence > previous_sequence
                and self.status is not None
                and self.status.get("state") == "busy"
            ),
            30,
            "new layout busy state"
        )

        if not saw_busy:
            return False

        busy_sequence = self.status_sequence

        self.get_logger().info(
            "Robot is generating and checking the new layout..."
        )

        # Then wait for a status published AFTER busy.
        completed = self.spin_wait(
            lambda: (
                self.status_sequence > busy_sequence
                and self.status is not None
                and self.status.get("state") in ("idle", "error")
            ),
            180,
            "layout completion"
        )

        if not completed:
            return False

        if self.status.get("state") == "error":
            self.get_logger().error(
                "Layout generation failed: "
                + self.status.get("message", "Unknown error")
            )
            return False

        self.get_logger().info(
            "Layout ready: " + self.status.get("message", "")
        )

        return True

    def capture_image(self, layout_number):
        ready_time = time.monotonic()

        self.get_logger().info(
            "Waiting for a fresh camera frame..."
        )

        # Allow the scene to settle and require a new image.
        fresh_frame = self.spin_wait(
            lambda: (
                self.latest_frame is not None
                and self.latest_image_time >= ready_time + 0.7
            ),
            15,
            "fresh camera image"
        )

        if not fresh_frame:
            return False

        filename = f"layout_{layout_number:04d}.jpg"
        image_path = self.output_dir / filename

        if not cv2.imwrite(
            str(image_path),
            self.latest_frame
        ):
            self.get_logger().error(
                f"Could not save {image_path}"
            )
            return False

        self.get_logger().info(
            f"Saved layout {layout_number}: {image_path}"
        )

        return True


def main():
    parser = argparse.ArgumentParser(
        description="Collect images from randomized Gazebo layouts."
    )

    parser.add_argument(
        "--layouts",
        type=int,
        default=30,
        help="Number of successful layouts to collect."
    )

    parser.add_argument(
        "--output",
        default="dataset/images/train",
        help="Image output directory."
    )

    args = parser.parse_args()

    if args.layouts <= 0:
        parser.error("--layouts must be greater than zero")

    rclpy.init()

    collector = RandomDatasetCollector(args.output)

    successful = 0

    try:
        # Wait until the simulation's status publisher is available.
        connected = collector.spin_wait(
            lambda: collector.status_sub.get_publisher_count() > 0,
            20,
            "status publisher connection"
        )

        if not connected:
            return

        # Wait for the robot's initial startup to complete.
        if not collector.wait_for_initial_idle():
            return

        # Wait until the layout subscriber is discovered.
        connected = collector.spin_wait(
            lambda: collector.layout_pub.get_subscription_count() > 0,
            20,
            "layout subscriber connection"
        )

        if not connected:
            return

        print(f"\nCollecting {args.layouts} randomized layouts.\n")

        for layout_number in range(1, args.layouts + 1):

            print(
                f"\n========== Layout {layout_number}/"
                f"{args.layouts} =========="
            )

            if not collector.request_new_layout():
                print(
                    "\nCollection stopped because layout generation "
                    "did not complete successfully."
                )
                break

            if not collector.capture_image(layout_number):
                print("\nCollection stopped because image capture failed.")
                break

            successful += 1

            print(
                f"Progress: {successful}/{args.layouts} layouts collected."
            )

        print("\n========== COLLECTION SUMMARY ==========")
        print(f"Successful layouts: {successful}/{args.layouts}")
        print(f"Image directory: {collector.output_dir.resolve()}")

    except KeyboardInterrupt:
        print("\nCollection interrupted by user.")

    finally:
        collector.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
