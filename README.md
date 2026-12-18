# 🤖 5-DOF Robotic Arm | ROS 2 Control

\<p align="center">   \<strong>A 5-Degree-of-Freedom Robotic Arm with ROS 2 Integration\</strong> \</p>

\<p align="center">   \<img src="[https://img.shields.io/badge/ROS_2-Jazzy-blue?logo=ros](https://img.shields.io/badge/ROS_2-Jazzy-blue?logo=ros)" alt="ROS 2"/>   \<img src="[https://img.shields.io/badge/Python-3.x-yellow?logo=python](https://img.shields.io/badge/Python-3.x-yellow?logo=python)" alt="Python"/>   \<img src="[https://img.shields.io/badge/Robotics-Manipulation-orange](https://img.shields.io/badge/Robotics-Manipulation-orange)" alt="Robotics"/> \</p>

---

## 📌 Overview

This project implements a **5-DOF robotic arm integrated with ROS 2**, featuring camera-based calibration, interactive click-to-move control, and automated object pickup.

The system uses camera vision and coordinate mapping to translate image-space positions into robotic arm movements.

## ⚙️ Features

- **Camera Calibration:** Calibrate the camera using ArUco markers.
- **Click-to-Move:** Control the robotic arm by clicking on positions in the camera feed.
- **Object Pickup:** Execute object-picking operations using vision-based positioning.
- **ROS 2 Integration:** Modular ROS 2 nodes for different robotic operations.

## 🚀 Getting Started

### 1. Initialize ROS 2 Workspace

Navigate to your ROS 2 workspace and source the environment:

```bash
cd ~/your_ws
source install/setup.bash
```

### 2. Camera Calibration

Run the camera calibration node:

```bash
ros2 run arm_pose_goal camera_calibration
```

**Instructions:**

- Place the ArUco markers in the camera's field of view.
- Use Marker ID: `0`.
- Marker Size: `150 mm`.

### 3. Click-to-Move Control

Launch the interactive control node:

```bash
ros2 run arm_pose_goal click_to_move
```

**Instructions:**

- Click on the center of the robot's base.
- Click on the positive X-axis direction to establish the coordinate reference.
- The positive X direction is typically aligned with the 90° base direction.

### 4. Object Pickup

Execute the object pickup operation:

```bash
ros2 run arm_pose_goal object_pickup
```

This launches the object-picking routine.

---

## 📂 ROS 2 Package

| Package         | Description                                                  |
| --------------- | ------------------------------------------------------------ |
| `arm_pose_goal` | Camera calibration, click-to-move control, and object pickup |

## 🛠️ Technologies

- ROS 2
- Python
- OpenCV
- ArUco Marker Detection
- Robotic Manipulation

---

## 👨‍💻 Author

Developed as a robotics project exploring ROS 2, computer vision, and robotic arm manipulation.

