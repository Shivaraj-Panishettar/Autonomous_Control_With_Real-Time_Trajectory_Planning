#!/usr/bin/env python3
import math
from typing import List, Tuple

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, Image
from sensor_msgs_py import point_cloud2


class VLP16VizNode(Node):
    """Pure visualization node for real-time VLP16 LiDAR data."""

    def __init__(self):
        super().__init__('vlp16_viz_node')
        self.bridge = CvBridge()

        # Parameters
        self.lidar_topic = self.declare_parameter(
            'lidar_topic', '/vlp16/points'
        ).get_parameter_value().string_value
        self.image_topic = self.declare_parameter(
            'image_topic', '/vlp16/topdown_image'
        ).get_parameter_value().string_value

        self.range_forward = float(
            self.declare_parameter('range_forward', 30.0).value
        )
        self.range_side = float(
            self.declare_parameter('range_side', 15.0).value
        )
        self.max_points = int(
            self.declare_parameter('max_points', 5000).value
        )

        # Canvas parameters
        self.canvas_size = int(
            self.declare_parameter('canvas_size', 600).value
        )

        # ROS interfaces
        self.pc_sub = self.create_subscription(
            PointCloud2, self.lidar_topic, self.lidar_callback, 10
        )
        self.img_pub = self.create_publisher(Image, self.image_topic, 10)

        self.get_logger().info(
            f"VLP16VizNode listening on '{self.lidar_topic}', publishing images on '{self.image_topic}'"
        )

    # ------------------------------------------------------------------ #
    # Callbacks
    # ------------------------------------------------------------------ #
    def lidar_callback(self, msg: PointCloud2):
        points = self._extract_points(msg)
        image = self._render_topdown(points)

        try:
            ros_img = self.bridge.cv2_to_imgmsg(image, encoding='bgr8')
            self.img_pub.publish(ros_img)
        except Exception as exc:  # pylint: disable=broad-except
            self.get_logger().error(f"Failed to publish LiDAR image: {exc}")

    # ------------------------------------------------------------------ #
    # Helpers
    # ------------------------------------------------------------------ #
    def _extract_points(self, msg: PointCloud2) -> List[Tuple[float, float]]:
        pts: List[Tuple[float, float]] = []
        try:
            for p in point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True):
                x, y, z = p
                if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
                    continue
                if x < 0.0 or x > self.range_forward:
                    continue
                if abs(y) > self.range_side or abs(z) > 3.0:
                    continue
                pts.append((float(x), float(y)))
                if len(pts) >= self.max_points:
                    break
        except Exception as exc:  # pylint: disable=broad-except
            self.get_logger().warn(f"LiDAR parse error: {exc}")
        return pts

    def _render_topdown(self, points: List[Tuple[float, float]]) -> np.ndarray:
        size = self.canvas_size
        img = np.zeros((size, size, 3), dtype=np.uint8)
        img[:] = (20, 20, 20)

        if not points:
            cv2.putText(img, "No LiDAR points", (15, size // 2),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (180, 180, 180), 2)
            return img

        # Draw axes (vehicle at bottom center facing up)
        cx = size // 2
        cy = size - 20
        cv2.circle(img, (cx, cy), 5, (0, 255, 0), -1)
        cv2.line(img, (cx, cy), (cx, 20), (80, 80, 80), 1)

        for x, y in points:
            # x: forward, y: left (+) / right (-)
            px = int(
                cx + np.clip(y / self.range_side, -1.0, 1.0) * (size * 0.45)
            )
            py = int(
                cy - np.clip(x / self.range_forward, 0.0, 1.0) * (size * 0.8)
            )
            cv2.circle(img, (px, py), 1, (0, 200, 255), -1)

        cv2.putText(
            img,
            "VLP16 TOP-DOWN (x fwd / y left)",
            (15, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (220, 220, 220),
            1,
        )
        return img


def main(args=None):
    rclpy.init(args=args)
    node = VLP16VizNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


