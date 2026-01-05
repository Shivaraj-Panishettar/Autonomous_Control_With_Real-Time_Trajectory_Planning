#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String, Float64
from cv_bridge import CvBridge
import cv2
import numpy as np
from ultralytics import YOLO
import json

class ObjectDetectionNode(Node):
    def __init__(self):
        super().__init__('object_detection_node')
        self.bridge = CvBridge()

        # Load YOLO model
        self.model = YOLO("yolov8n.pt")
        self.model.to("cpu")

        # Correct RealSense topics FOR YOUR SYSTEM
        self.rgb_topic   = "/camera/camera/color/image_raw"
        self.depth_topic = "/camera/camera/depth/image_rect_raw"

        # Subscribe to camera topics
        self.rgb_sub = self.create_subscription(Image, self.rgb_topic, self.rgb_callback, 10)
        self.depth_sub = self.create_subscription(Image, self.depth_topic, self.depth_callback, 10)

        # Publishers
        self.image_pub = self.create_publisher(Image, '/object_detection/output_image', 10)
        self.data_pub = self.create_publisher(String, '/object_detection/detections', 10)
        self.stop_pub = self.create_publisher(Float64, '/dbw/auto/cmd_vel', 10)

        # Will hold the latest depth frame (aligned later to RGB resolution)
        self.depth_raw = None
        self.get_logger().info("ObjectDetectionNode READY with correct topics.")

        # Allowed classes
        self.allowed_classes = {"person"}

    def depth_callback(self, msg):
        depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        if depth.dtype != np.float32:
            depth = depth.astype(np.float32)
        self.depth_raw = depth  # store raw depth

    def rgb_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        h, w, _ = frame.shape

        # Resize depth to match color (IMPORTANT)
        if self.depth_raw is not None:
            depth_aligned = cv2.resize(self.depth_raw, (w, h))
        else:
            depth_aligned = None

        results = self.model.predict(frame, conf=0.55, verbose=False)

        detections = []
        stop_flag = False

        for r in results:
            for box in r.boxes:
                cls = self.model.names[int(box.cls[0])]

                if cls not in self.allowed_classes:
                    continue

                x1, y1, x2, y2 = map(int, box.xyxy[0])
                x1 = max(0, min(x1, w - 1))
                x2 = max(0, min(x2, w - 1))
                y1 = max(0, min(y1, h - 1))
                y2 = max(0, min(y2, h - 1))

                # Distance extraction
                distance = 0.0
                cx = int((x1 + x2) / 2)
                cy = int((y1 + y2) / 2)
                if depth_aligned is not None:
                    cx_clamped = int(np.clip(cx, 2, w - 3)) if w >= 5 else cx
                    cy_clamped = int(np.clip(cy, 2, h - 3)) if h >= 5 else cy
                    patch = depth_aligned[cy_clamped-2:cy_clamped+3, cx_clamped-2:cx_clamped+3]
                    valid = patch[(patch > 0) & (patch < 10000)]
                    if valid.size > 0:
                        distance = float(np.median(valid) / 1000.0)  # mm → m

                # STOP if person detected
                if cls == "person":
                    stop_flag = True

                # Draw bbox
                label = f"{cls} {distance:.2f}m"
                cv2.rectangle(frame, (x1, y1), (x2, y2), (0,255,0), 2)
                cv2.putText(frame, label, (x1, y1-5), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,255,0), 2)

                confidence = float(box.conf[0]) if box.conf is not None else 0.0
                cx_norm = round(cx / w, 4) if w > 0 else 0.0
                cy_norm = round(cy / h, 4) if h > 0 else 0.0
                detections.append({
                    "class": cls,
                    "distance": round(distance, 2),
                    "confidence": round(confidence, 3),
                    "bbox": [x1, y1, x2, y2],
                    "cx_norm": cx_norm,
                    "cy_norm": cy_norm
                })

        # Publish STOP
        if stop_flag:
            msg = Float64()
            msg.data = 0.0
            self.stop_pub.publish(msg)
            self.get_logger().warn("🚨 PERSON DETECTED → STOP COMMAND SENT")

        # Publish outputs
        self.image_pub.publish(self.bridge.cv2_to_imgmsg(frame, 'bgr8'))
        json_msg = String()
        json_msg.data = json.dumps(detections)
        self.data_pub.publish(json_msg)

def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetectionNode()
    rclpy.spin(node)

if __name__ == '__main__':
    main()

