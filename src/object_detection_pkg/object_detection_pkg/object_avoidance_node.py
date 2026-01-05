#!/usr/bin/env python3
import json
from typing import List, Optional, Dict, Any, Tuple

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import String, Float64
from sensor_msgs_py import point_cloud2


class ObjectAvoidanceNode(Node):
    def __init__(self):
        super().__init__('object_avoidance_node')
        self.bridge = CvBridge()

        # Parameters (with sensible defaults that align with launch file)
        self.rgb_topic = self.declare_parameter(
            'rgb_topic', '/camera/camera/color/image_raw'
        ).get_parameter_value().string_value
        self.detections_topic = self.declare_parameter(
            'detections_topic', '/object_detection/detections'
        ).get_parameter_value().string_value
        self.visualization_topic = self.declare_parameter(
            'visualization_topic', '/object_avoidance/visualization'
        ).get_parameter_value().string_value
        self.steering_topic = self.declare_parameter(
            'steering_topic', '/dbw/auto/cmd_steer'
        ).get_parameter_value().string_value
        self.speed_topic = self.declare_parameter(
            'speed_topic', '/dbw/auto/cmd_vel'
        ).get_parameter_value().string_value

        self.stop_distance_m = float(
            self.declare_parameter('distance_threshold', 2.0).value
        )
        self.stop_release_margin = float(
            self.declare_parameter('resume_margin', 0.5).value
        )
        maneuver_buffer = float(
            self.declare_parameter('maneuver_buffer', 1.5).value
        )
        self.avoid_distance_m = self.stop_distance_m + max(maneuver_buffer, 0.5)
        self.max_steering_angle = float(
            self.declare_parameter('max_steering_angle', 0.5).value
        )
        self.cruise_speed = float(
            self.declare_parameter('cruise_speed', 2.0).value
        )
        self.avoid_speed = float(
            self.declare_parameter('avoid_speed', 1.2).value
        )

        # ROS interfaces
        self.lidar_topic = self.declare_parameter(
            'lidar_topic', '/vlp16/points'
        ).get_parameter_value().string_value
        self.lidar_range_forward = float(
            self.declare_parameter('lidar_range_forward', 20.0).value
        )
        self.lidar_range_side = float(
            self.declare_parameter('lidar_range_side', 10.0).value
        )
        self.max_lidar_points = int(
            self.declare_parameter('lidar_max_points', 1200).value
        )

        self.rgb_sub = self.create_subscription(Image, self.rgb_topic, self.rgb_callback, 10)
        self.detections_sub = self.create_subscription(String, self.detections_topic, self.detections_callback, 10)
        self.lidar_sub = self.create_subscription(PointCloud2, self.lidar_topic, self.lidar_callback, 10)

        self.image_pub = self.create_publisher(Image, self.visualization_topic, 10)
        self.steer_pub = self.create_publisher(Float64, self.steering_topic, 10)
        self.speed_pub = self.create_publisher(Float64, self.speed_topic, 10)

        # Runtime caches
        self.current_frame: Optional[np.ndarray] = None
        self.latest_detections: List[Dict[str, Any]] = []
        self.latest_steer_cmd: float = 0.0
        self.latest_mode: str = "IDLE"
        self.stop_hold_active: bool = False
        self.speed_command: float = 0.0
        self.latest_lidar_xy: List[Tuple[float, float]] = []

        # Visualization helpers
        self.class_colors = {
            "person": (0, 0, 255),
            "car": (0, 165, 255),
            "bus": (0, 255, 0),
            "truck": (255, 0, 0),
            "bicycle": (255, 0, 255),
            "motorbike": (255, 255, 0),
        }
        self.max_visual_steer = np.degrees(self.max_steering_angle)
        self.trajectory_curve_gain = 0.45
        self.trajectory_steps = 18

        self.get_logger().info("ObjectAvoidanceNode READY (visualization + maneuver logic).")

    # ------------------------------------------------------------------ #
    # Callbacks
    # ------------------------------------------------------------------ #
    def rgb_callback(self, msg: Image):
        try:
            self.current_frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as exc:  # pylint: disable=broad-except
            self.get_logger().error(f"Failed to convert RGB image: {exc}")
            self.current_frame = None
            return

        self._render_overlay()

    def detections_callback(self, msg: String):
        try:
            data = json.loads(msg.data)
            if isinstance(data, list):
                self.latest_detections = data
            else:
                self.latest_detections = []
        except json.JSONDecodeError:
            self.get_logger().warn("Received malformed detection JSON.")
            self.latest_detections = []

        self._evaluate_behavior()
        self._render_overlay()

    def lidar_callback(self, msg: PointCloud2):
        try:
            points = []
            for point in point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True):
                x, y, z = point
                if not np.isfinite(x) or not np.isfinite(y) or not np.isfinite(z):
                    continue
                if x < 0.0 or x > self.lidar_range_forward:
                    continue
                if abs(y) > self.lidar_range_side or abs(z) > 3.0:
                    continue
                points.append((float(x), float(y)))
                if len(points) >= self.max_lidar_points:
                    break
            self.latest_lidar_xy = points
        except Exception as exc:  # pylint: disable=broad-except
            self.get_logger().warn(f"LiDAR parse failed: {exc}")
            self.latest_lidar_xy = []

    # ------------------------------------------------------------------ #
    # Core logic
    # ------------------------------------------------------------------ #
    def _evaluate_behavior(self):
        closest = self._closest_detection()

        min_distance = closest.get("distance", 0.0) if closest else None
        if min_distance is not None and min_distance <= self.stop_distance_m:
            self.stop_hold_active = True
        elif self.stop_hold_active:
            if closest is None or (closest.get("distance", 0.0) or 0.0) > (self.stop_distance_m + self.stop_release_margin):
                self.stop_hold_active = False

        if self.stop_hold_active:
            self._publish_motion(0.0, 0.0)
            self.latest_mode = "STOP"
            return

        if closest is None:
            self._publish_motion(self.cruise_speed, 0.0)
            self.latest_mode = "CRUISE"
            return

        distance = closest.get("distance", 0.0) or 0.0
        if distance <= self.avoid_distance_m:
            steer_cmd = self._compute_steer_command(closest)
            self._publish_motion(self.avoid_speed, steer_cmd)
            self.latest_mode = "AVOID"
            return

        self._publish_motion(self.cruise_speed, 0.0)
        self.latest_mode = "CRUISE"

    def _closest_detection(self) -> Optional[Dict[str, Any]]:
        valid = [det for det in self.latest_detections if det.get("distance", 0.0) > 0.0]
        if not valid:
            return None
        return min(valid, key=lambda det: det.get("distance", 0.0))

    def _compute_steer_command(self, detection: Dict[str, Any]) -> float:
        cx_norm = detection.get("cx_norm")
        if cx_norm is None and "bbox" in detection and self.current_frame is not None:
            x1, _, x2, _ = detection["bbox"]
            width = float(self.current_frame.shape[1]) if self.current_frame is not None else 0.0
            if width > 0.0:
                cx_norm = ((x1 + x2) / 2.0) / width

        if cx_norm is None:
            return 0.0

        offset = float(cx_norm) - 0.5
        steer = np.clip(-offset * 2.0 * self.max_steering_angle, -self.max_steering_angle, self.max_steering_angle)
        self.latest_steer_cmd = float(steer)
        return self.latest_steer_cmd

    def _publish_motion(self, speed: float, steer: float):
        speed_msg = Float64()
        speed_msg.data = float(speed)
        steer_msg = Float64()
        steer_msg.data = float(steer)
        self.speed_pub.publish(speed_msg)
        self.steer_pub.publish(steer_msg)
        self.speed_command = float(speed)
        self.latest_steer_cmd = float(steer)

    # ------------------------------------------------------------------ #
    # Visualization helpers
    # ------------------------------------------------------------------ #
    def _render_overlay(self):
        if self.current_frame is None:
            return

        frame = self.current_frame.copy()
        overlay = frame.copy()
        label_regions = []

        for det in self.latest_detections:
            bbox = det.get("bbox")
            if not bbox or len(bbox) != 4:
                continue
            x1, y1, x2, y2 = [int(val) for val in bbox]
            color = self.class_colors.get(det.get("class", ""), (255, 255, 255))
            cv2.rectangle(overlay, (x1, y1), (x2, y2), color, thickness=-1)
            label = f"{det.get('class', 'obj')} {det.get('distance', 0.0):.2f}m"
            label_regions.append((x1, y1, x2, y2, label, color))

        if label_regions:
            frame = cv2.addWeighted(overlay, 0.35, frame, 0.65, 0)
            for x1, y1, x2, y2, label, color in label_regions:
                cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
                cv2.putText(frame, label, (x1, max(y1 - 6, 15)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)

        self._draw_trajectory(frame)
        self._draw_trajectory(frame)
        self._draw_status_banner(frame)
        self._draw_lidar_inset(frame)

        try:
            ros_image = self.bridge.cv2_to_imgmsg(frame, 'bgr8')
            self.image_pub.publish(ros_image)
        except Exception as exc:  # pylint: disable=broad-except
            self.get_logger().error(f"Failed to publish avoidance visualization: {exc}")

    def _draw_trajectory(self, frame: np.ndarray):
        if frame is None or self.trajectory_steps <= 1:
            return

        h, w = frame.shape[:2]
        if h == 0 or w == 0:
            return

        norm = 0.0
        if self.max_steering_angle > 0.0:
            norm = np.clip(self.latest_steer_cmd / self.max_steering_angle, -1.0, 1.0)

        center_x = w // 2
        points = []
        for idx in range(1, self.trajectory_steps + 1):
            progress = idx / self.trajectory_steps
            y = h - int(progress * h * 0.85)
            offset = int(self.trajectory_curve_gain * norm * (progress ** 2) * w * 0.5)
            x = np.clip(center_x + offset, 0, w - 1)
            points.append([x, y])

        if len(points) >= 2:
            pts = np.array(points, dtype=np.int32)
            color = (0, 255, 255) if self.speed_command > 0.0 else (200, 200, 200)
            cv2.polylines(frame, [pts], False, color, 2)
            for pt in pts[::3]:
                cv2.circle(frame, tuple(pt), 3, color, -1)

    def _draw_status_banner(self, frame: np.ndarray):
        speed_display = self.speed_command
        status_text = (
            f"MODE: {self.latest_mode} | "
            f"STEER: {np.degrees(self.latest_steer_cmd):.1f} deg | "
            f"SPEED CMD: {speed_display:.1f} m/s"
        )
        cv2.rectangle(frame, (0, 0), (frame.shape[1], 30), (0, 0, 0), -1)
        cv2.putText(frame, status_text, (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)

    def _draw_lidar_inset(self, frame: np.ndarray):
        if not self.latest_lidar_xy:
            return

        inset_size = 220
        canvas = np.zeros((inset_size, inset_size, 3), dtype=np.uint8)
        canvas[:] = (30, 30, 30)

        for x, y in self.latest_lidar_xy:
            px = inset_size - int(np.clip(x / self.lidar_range_forward, 0.0, 1.0) * inset_size)
            py = int(
                np.clip(
                    (0.5 - (y / (2 * self.lidar_range_side))) * inset_size,
                    0,
                    inset_size - 1,
                )
            )
            cv2.circle(canvas, (px, py), 1, (0, 200, 255), -1)

        cv2.putText(canvas, "VLP16 TOP-DOWN", (10, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
        cv2.line(canvas, (0, inset_size - 1), (inset_size, inset_size - 1), (100, 100, 100), 1)

        h, w = frame.shape[:2]
        x_start = max(w - inset_size - 20, 0)
        y_start = max(h - inset_size - 20, 0)
        roi = frame[y_start:y_start + inset_size, x_start:x_start + inset_size]
        if roi.shape[:2] == canvas.shape[:2]:
            blended = cv2.addWeighted(roi, 0.4, canvas, 0.6, 0)
            frame[y_start:y_start + inset_size, x_start:x_start + inset_size] = blended


def main(args=None):
    rclpy.init(args=args)
    node = ObjectAvoidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


