# GroceryGizmo 🛒🤖  
**Autonomous Robot Grocery Assistant**

🔗 **Project Website & Demo:** https://grocerygizmo.pchrisoc.com/

GroceryGizmo is an end-to-end robotic manipulation system built on **ROS 2** that automates grocery loading using a robot. The system detects AR-tagged grocery items, plans collision-free motions, and places them into tagged locations inside a refrigerator using a **6-DoF Omron TM5-700 collaborative robot**.

This project was developed as part of **EECS 106A: Introduction to Robotics** at UC Berkeley.

---

## System Overview

GroceryGizmo integrates **sensing, planning, and actuation** into a single autonomous pipeline.

**Hardware**
- Omron **TM5-700 6-DoF** collaborative robot arm  
- **Robotiq 2F-140** adaptive gripper  
- **Intel RealSense** camera  
- Custom CAD camera mount
- AR-tagged grocery items and fridge placement locations  

**Software**
- **ROS 2 (Humble)**
- **OpenCV ArUco** for computer vision
- **MoveIt 2** for inverse kinematics and motion planning
- **TM ROS driver** for robot control
- Custom Python GUI for monitoring and interaction

---

## Running the System

### Prerequisites
- ROS 2 Humble
- Omron TM ROS 2 driver installed and configured (external repository)
- MoveIt 2 configuration for the TM5-700
- Intel RealSense SDK
- OpenCV with ArUco support

### Launch
```bash
# Enter ROS 2 environment
distrobox enter ros2h

# Navigate to your ROS 2 workspace (e.g. grocery_gizmo)
cd grocery_gizmo

# Source the workspace
source install/setup.bash

# Launch the full GroceryGizmo system
ros2 launch tm5_grocery_gizmo launch.py
```
---

## Autonomous Pipeline

### Sensing
- Detects AR tags from the RealSense RGB stream using OpenCV ArUco
- Estimates 6-DoF poses using calibrated camera intrinsics 
- Publishes the nearest detected tag pose as a `PointStamped` message and TF frame

### Planning
- Selects the nearest reachable grocery item via AR tag detection
- Maps object AR tag IDs to fridge AR tag IDs
- Transforms poses through the TF chain (camera → flange → base)
- Computes collision-free trajectories using MoveIt's inverse kinematics solver and motion planning pipeline

### Actuation
- Executes joint-space motion on the TM5-700 to move and align with target object
- Grasps items with the Robotiq gripper
- Places items accurately into constrained fridge spaces

---

## Core Components

### AR Tag Detector Service
- Runs OpenCV ArUco detection with tuned parameters for reliability
- Performs pose estimation using `solvePnP`
- Broadcasts TF frames and RViz visualization markers
- Can be enabled or disabled at runtime via a ROS service

### Robot GUI & Execution Node
- Displays live joint positions and robot state
- Interfaces with MoveIt IK solutions
- Sends safe motion commands to TM5-700 robot
- Acts as the main execution and monitoring interface

### System Launch
- Brings up all required nodes in a single command:
  - TM driver
  - Robot state publisher
  - Static camera-to-flange transform
  - RealSense camera
  - AR tag detection
  - MoveIt `move_group`
  - GUI node

---

## Results

### GroceryGizmo successfully demonstrated:
- Reliable AR-tag detection on real grocery items
- Stable pose estimation and navigation to corresponding fridge locations
- Autonomous pick-and-place into constrained fridge spaces
- Ability to open fridge doors and sort items by size

---

## Team

### UC Berkeley Undergraduates
- Arya Sasikumar - Sensing & Execution
- Gursimar Virk - Manipulation & CAD 
- Yamuna Rao - Perception & Planning
- Divya Krishnaswamy - Testing & Integration
- Patrick O'Connor - Web & CAD

For additional videos, diagrams, and system architecture details, see the project website linked above.
