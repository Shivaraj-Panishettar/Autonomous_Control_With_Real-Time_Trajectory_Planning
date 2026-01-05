# Object Detection & Avoidance Package

A ROS 2 package for real-time object detection, avoidance, and visualization using YOLOv8, Intel RealSense depth camera, and VLP16 LiDAR.

## Features

- **YOLOv8 Object Detection**: Real-time object detection with distance estimation using depth camera
- **Obstacle Avoidance**: Intelligent steering and speed control based on detected objects
- **Trajectory Visualization**: Visual trajectory path showing predicted vehicle movement
- **VLP16 LiDAR Visualization**: Real-time top-down view of LiDAR point cloud data
- **Object Masking**: Color-coded masks for different object classes
- **Stop & Resume Logic**: Vehicle stops at 2m threshold and resumes when path is clear

## Architecture

### Nodes

1. **`object_detection_node`** - YOLOv8-based object detection with depth estimation
   - Subscribes to RGB and depth images
   - Publishes detections as JSON and annotated images
   - Estimates distance to detected objects using depth data

2. **`object_avoidance_node`** - Obstacle avoidance and vehicle control
   - Subscribes to detections and RGB images
   - Computes steering and speed commands based on object proximity
   - Publishes visualization with trajectory overlay
   - Controls vehicle stop/resume behavior

3. **`vlp16_viz_node`** - VLP16 LiDAR visualization
   - Subscribes to LiDAR point cloud data
   - Publishes top-down view as an image

## Requirements

### ROS 2
- ROS 2 (tested on Humble/Jazzy)
- Python 3.8+

### System Dependencies
```bash
sudo apt update
sudo apt install -y \
    python3-pip \
    python3-pyqt5 \
    python3-opencv \
    ros-$ROS_DISTRO-cv-bridge \
    ros-$ROS_DISTRO-sensor-msgs \
    ros-$ROS_DISTRO-launch-ros
```

### Python Dependencies
```bash
pip3 install ultralytics torch torchvision numpy opencv-python
```

Or use the requirements file:
```bash
pip3 install -r requirements.txt
```

## Installation

1. Clone this repository into your ROS 2 workspace `src` directory:
```bash
cd ~/your_ros2_ws/src
git clone <your-repo-url> object_detection_pkg
```

2. Install dependencies:
```bash
cd ~/your_ros2_ws
rosdep install --from-paths src --ignore-src -r -y
```

3. Build the package:
```bash
colcon build --packages-select object_detection_pkg
source install/setup.bash
```

## Usage

### Running Individual Nodes

#### Object Detection Node
```bash
ros2 run object_detection_pkg object_detection_node
```

**Topics:**
- Subscribes: `/camera/camera/color/image_raw`, `/camera/camera/depth/image_rect_raw`
- Publishes: `/object_detection/output_image`, `/object_detection/detections`

#### Object Avoidance Node
```bash
ros2 run object_detection_pkg object_avoidance_node \
  --ros-args \
  -p distance_threshold:=2.0 \
  -p max_steering_angle:=0.5 \
  -p cruise_speed:=2.0
```

**Topics:**
- Subscribes: `/camera/camera/color/image_raw`, `/object_detection/detections`
- Publishes: `/object_avoidance/visualization`, `/dbw/auto/cmd_steer`, `/dbw/auto/cmd_vel`

**Parameters:**
- `distance_threshold` (default: 2.0): Distance in meters below which vehicle stops
- `max_steering_angle` (default: 0.5): Maximum steering angle in radians
- `cruise_speed` (default: 2.0): Nominal speed in m/s when path is clear
- `avoid_speed` (default: 1.2): Speed during avoidance maneuvers

#### VLP16 Visualization Node
```bash
ros2 run object_detection_pkg vlp16_viz_node \
  --ros-args \
  -p lidar_topic:=/vlp16/points \
  -p range_forward:=30.0 \
  -p range_side:=15.0
```

**Topics:**
- Subscribes: `/vlp16/points` (PointCloud2)
- Publishes: `/vlp16/topdown_image` (Image)

**Parameters:**
- `lidar_topic` (default: `/vlp16/points`): LiDAR point cloud topic
- `range_forward` (default: 30.0): Forward range in meters
- `range_side` (default: 15.0): Side range in meters
- `canvas_size` (default: 600): Visualization canvas size in pixels

### Viewing Outputs

#### Visualize Detection Output
```bash
rqt_image_view /object_detection/output_image
```

#### Visualize Avoidance Visualization
```bash
rqt_image_view /object_avoidance/visualization
```

#### Visualize LiDAR Top-Down View
```bash
rqt_image_view /vlp16/topdown_image
```

#### Monitor Detections
```bash
ros2 topic echo /object_detection/detections
```

#### Monitor Vehicle Commands
```bash
ros2 topic echo /dbw/auto/cmd_steer
ros2 topic echo /dbw/auto/cmd_vel
```

## Behavior

### Stop & Resume Logic

- **Stop Threshold**: When any detected object is at or below 2.0 meters (configurable via `distance_threshold`), the vehicle stops completely.
- **Resume Condition**: The vehicle remains stopped until all detected objects move beyond the stop threshold plus a safety margin.
- **Avoidance Mode**: When objects are detected between the stop threshold and avoidance threshold, the vehicle maneuvers around them using computed steering commands.

### Object Classes

Currently configured to detect:
- Person
- Car
- Bus
- Truck
- Bicycle
- Motorbike

### Visualization Features

- **Color-Coded Masks**: Different colors for different object classes
- **Trajectory Path**: White/yellow path showing predicted vehicle movement
- **Status Banner**: Real-time display of mode (CRUISE/AVOID/STOP), steering angle, and speed command
- **Distance Labels**: Distance to each detected object displayed on bounding boxes

## Configuration

### Topic Remapping

If your camera or DBW topics use different names, remap them:

```bash
ros2 run object_detection_pkg object_detection_node \
  --ros-args \
  -r /camera/camera/color/image_raw:=/your_camera/color/image \
  -r /camera/camera/depth/image_rect_raw:=/your_camera/depth/image
```

### Model File

The YOLO model (`yolov8n.pt`) is automatically downloaded on first run by the `ultralytics` library. If you want to use a different model, modify `object_detection_node.py`:

```python
self.model = YOLO("yolov8s.pt")  # or yolov8m.pt, yolov8l.pt, yolov8x.pt
```

## Troubleshooting

### No Depth Data
- Verify depth camera is publishing: `ros2 topic echo /camera/camera/depth/image_rect_raw`
- Check topic names match your camera configuration
- Ensure depth encoding is compatible (16UC1 or 32FC1)

### No Detections
- Verify RGB camera is publishing: `ros2 topic echo /camera/camera/color/image_raw`
- Check YOLO model is downloaded (first run may take time)
- Verify object classes are in allowed list

### Steering Not Updating
- Check `/dbw/auto/cmd_steer` topic is publishing: `ros2 topic echo /dbw/auto/cmd_steer`
- Verify your DBW system is subscribed to the correct topic
- Check for errors in node logs: `ros2 run object_detection_pkg object_avoidance_node`

### LiDAR Not Visualizing
- Verify LiDAR is publishing: `ros2 topic echo /vlp16/points --once`
- Check topic name matches your LiDAR configuration
- Verify `sensor_msgs_py` is installed: `pip3 install sensor_msgs_py`

## License

MIT License - see [LICENSE](../LICENSE) file for details.

## Contributing

Contributions are welcome! Please feel free to submit a Pull Request.

## Author

Shiv
