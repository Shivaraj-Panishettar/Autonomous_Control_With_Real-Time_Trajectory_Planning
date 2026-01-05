# Object Detection & Avoidance Workspace

ROS 2 workspace for object detection, avoidance, and visualization using YOLOv8, Intel RealSense depth camera, and VLP16 LiDAR.

## Quick Start

1. **Clone and Setup**
```bash
git clone <repository-url> object_ws
cd object_ws
```

2. **Install Dependencies**
```bash
rosdep install --from-paths src --ignore-src -r -y
pip3 install -r src/object_detection_pkg/requirements.txt
```

3. **Build**
```bash
colcon build --packages-select object_detection_pkg
source install/setup.bash
```

4. **Run Nodes**
```bash
# Terminal 1: Object Detection
ros2 run object_detection_pkg object_detection_node

# Terminal 2: Object Avoidance
ros2 run object_detection_pkg object_avoidance_node

# Terminal 3: LiDAR Visualization (optional)
ros2 run object_detection_pkg vlp16_viz_node
```

## Package Structure

- `src/object_detection_pkg/` - Main ROS 2 package
  - See [package README](src/object_detection_pkg/README.md) for detailed documentation

## License

MIT License - see [LICENSE](LICENSE) file for details.

