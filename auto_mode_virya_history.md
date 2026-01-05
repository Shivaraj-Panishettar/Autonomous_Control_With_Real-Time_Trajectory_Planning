# 🚗 ROS 2 Drive-By-Wire (DBW) Setup & Run Guide

This guide provides a **complete, reproducible setup** for the ROS 2 **Drive-By-Wire (DBW)** system using a CAN bus interface, tested on **Ubuntu 22.04 / 24.04** with **ROS 2 Jazzy**.

---

## 🧰 1. System Preparation

Update your system and install dependencies:

```bash
sudo apt-get update
sudo apt-get install -y curl python3-pip git can-utils
```

---

## 🧩 2. ROS 2 Environment Setup

Add ROS 2 Jazzy to your environment permanently:

```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

Verify that ROS 2 is working:

```bash
ros2 topic list
```

---

## 🐍 3. Python Environment Setup

Upgrade `pip` and install required Python libraries:

```bash
python3 -m pip install --upgrade pip
pip3 install moviepy pillow imageio[ffmpeg]
```

If dependencies fail, rerun the above command.

---

## 🧱 4. Workspace Configuration

Navigate to your DBW workspace:

```bash
cd ~/dbw_ws
```

Build if not already built:

```bash
colcon build
```

Source the environment:

```bash
source install/setup.bash
```

---

## 🖧 5. CAN Bus Setup

Bring up the CAN interface (500 kbps bitrate):

```bash
sudo ip link set can0 up type can bitrate 500000
```

Check CAN data stream:

```bash
candump can0
```

Filter for specific CAN ID (example: 797):

```bash
candump can0 | grep 797
```

Fix permission issues:

```bash
sudo chmod 777 /dev/ttyACM0
```

---

## 🚀 6. Launching the DBW Module

### Option 1 — Standard ROS 2 Launch

```bash
ros2 launch dbw_module_cpp dbw_launch.py
```

### Option 2 — Using a Custom Bash Script

Create the file:

```bash
nano dbw_launch.bash
```

Paste the following contents:

```bash
#!/bin/bash
# ================================
# 🚗 DBW Launch Script (dbw_launch.bash)
# ================================

# Source environments
source /opt/ros/jazzy/setup.bash
source ~/dbw_ws/install/setup.bash

# Bring up CAN interface
sudo ip link set can0 up type can bitrate 500000

# Launch the DBW module
ros2 launch dbw_module_cpp dbw_launch.py
```

Make it executable:

```bash
chmod +x dbw_launch.bash
```

Run it:

```bash
bash dbw_launch.bash
```

---

## 📡 7. ROS 2 Topic Interaction

### List all active topics
```bash
ros2 topic list
```

### Get topic information
```bash
ros2 topic info /dbw/auto/cmd_steer
```

### Echo live feedback
```bash
ros2 topic echo /dbw/feedback/current_steer
ros2 topic echo /dbw/feedback/vehicle_speed
```

---

## 🕹️ 8. Sending Control Commands

### Keep system active (deadman switch)
```bash
ros2 topic pub -r 20 /dbw/deadman_switch std_msgs/String "data: 'Auto'"
```

### Control vehicle velocity
```bash
ros2 topic pub -r 20 /dbw/auto/cmd_vel std_msgs/Float64 "{data: 1.0}"
```

### Send steering commands
```bash
ros2 topic pub -r 20 /dbw/auto/cmd_steer std_msgs/Float64 "{data: 10.0}"
ros2 topic pub -r 20 /dbw/auto/cmd_steer std_msgs/Float64 "{data: 20.0}"
```

### Brake and indicator control
```bash
ros2 topic pub /dbw/auto/brake std_msgs/msg/Bool "{data:false}"
ros2 topic pub /dbw/auto/indicator std_msgs/msg/Int32 "{data: 2}"   # Right indicator
ros2 topic pub /dbw/auto/indicator std_msgs/msg/Int32 "{data: 0}"   # Off
```

---

## 🔍 9. Diagnostics & Monitoring

### Check active ROS 2 processes
```bash
ps aux | grep ros
```

### Check CAN processes
```bash
ps aux | grep can
```

### Kill a process by ID
```bash
sudo kill -9 <pid>
```

---

## 🧹 10. System Maintenance

### Remove temporary admin users
```bash
sudo userdel -r tempadmin
cat /etc/passwd | grep tempadmin
```

### View all system users
```bash
cat /etc/passwd
```

### Edit system hostname
```bash
sudo nano /etc/hostname
```

### Reboot system
```bash
sudo reboot
```

---


## 🧠 Notes & Best Practices

* Always **source both** setup scripts before launching:
  ```bash
  source /opt/ros/jazzy/setup.bash
  source ~/dbw_ws/install/setup.bash
  ```
* Check CAN interface (`ifconfig` or `ip link`) before launching ROS nodes.
* Ensure you have permission to access `/dev/ttyACM0` or `/dev/can0`.
* Maintain a simple, version-controlled `dbw_launch.bash` for reproducibility.

---

## ✅ Example Launch Sequence

```bash
# 🧭 Terminal 1 — Setup
cd ~/dbw_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
sudo ip link set can0 up type can bitrate 500000

# 🚀 Terminal 2 — Launch DBW System
bash dbw_launch.bash

# 🕹️ Terminal 3 — Send Commands
ros2 topic pub -r 20 /dbw/auto/cmd_vel std_msgs/Float64 "{data: 1.0}"
ros2 topic pub -r 20 /dbw/auto/cmd_steer std_msgs/Float64 "{data: 15.0}"
```


