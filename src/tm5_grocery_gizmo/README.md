# My TM5 Apps

Custom ROS2 applications for the TM5-700 collaborative robot.

## Features

### 1. Camera Image Saver
Automatically saves images from the TM5-700's built-in camera every 2 seconds.

### 2. Robotiq Gripper Control
Simple open/close control for Robotiq grippers connected to the TM5-700 robot via TMScript commands.

## Prerequisites

1. **Install Python dependencies:**
```bash
distrobox enter ros2h
pip3 install flask waitress opencv-python numpy
```

2. **TM5-700 Robot Setup:**
   - Robot must be connected and in Listen mode
   - Vision node must be configured in TMflow

## Usage

### Setup Camera System

1. **On the TM5-700 TMflow:**
   - Create a Vision task project
   - Add a Vision node
   - Configure "AOI-only" mode
   - Set up External Detection with your PC's IP address
   - Format: `<your_pc_ip>:6189/api` (e.g., `169.254.242.100:6189/api`)
   - Run the Vision project

2. **Start the camera image publisher (Terminal 1):**
```bash
distrobox enter ros2h
cd ~/ros2_ws/tmdriver_ws
source install/setup.bash
ros2 run tm_get_status image_talker
```

3. **Start the image saver (Terminal 2):**
```bash
distrobox enter ros2h
cd ~/ros2_ws/tmdriver_ws
source install/setup.bash
ros2 run my_tm5_apps save_camera_images
```

Images will be saved to: `~/tm5_camera_images/`

### Control Robotiq Gripper

**Prerequisites**: 
- Robotiq gripper must be connected to the TM5-700's end-effector port
- Robotiq components must be installed in TMflow (GRIPPER_ROBOTIQ_ADG_V201_OPEN/CLOSE/SET)
- TM driver must be running

**Quick Command Line Control:**
```bash
# Open gripper
ros2 service call /send_script tm_msgs/srv/SendScript "{id: 'grip', script: 'GRIPPER_ROBOTIQ_ADG_V201_OPEN'}"

# Close gripper
ros2 service call /send_script tm_msgs/srv/SendScript "{id: 'grip', script: 'GRIPPER_ROBOTIQ_ADG_V201_CLOSE'}"
```

**Using the Python Node (Recommended):**
```bash
distrobox enter ros2h
cd ~/ros2_ws/tmdriver_ws
source install/setup.bash
ros2 run my_tm5_apps gripper_tmscript
```

This will test the gripper by opening, closing, and setting a mid position.

**Using in Your Own Python Code:**
```python
from my_tm5_apps.robotiq_gripper_tmscript import RobotiqGripperTMScript
import rclpy

rclpy.init()
gripper = RobotiqGripperTMScript()

# Open gripper
gripper.open_gripper()

# Close gripper
gripper.close_gripper()

# Set specific position (0-255, 0=closed, 255=open)
gripper.set_gripper_position(128)  # 50% open
```

## Image Format

Images are saved as:
- Filename: `tm5_camera_YYYYMMDD_HHMMSS_####.jpg`
- Format: JPEG
- Interval: Every 2 seconds

## Stopping

Press `Ctrl+C` in the terminal running `save_camera_images` to stop.

## Directory Structure

```
my_tm5_apps/
├── my_tm5_apps/
│   ├── __init__.py
│   ├── camera_image_saver.py        # Camera image capture node
│   ├── robotiq_gripper_control.py   # Robotiq gripper IO control (deprecated)
│   └── robotiq_gripper_tmscript.py  # Robotiq gripper TMScript control (recommended)
├── package.xml
├── setup.py
└── README.md
```

## Adding More Applications

To add more custom scripts:

1. Create a new Python file in `my_tm5_apps/`
2. Add entry point in `setup.py`:
```python
entry_points={
    'console_scripts': [
        'save_camera_images = my_tm5_apps.camera_image_saver:main',
        'your_new_app = my_tm5_apps.your_new_script:main',  # Add here
    ],
},
```
3. Rebuild: `colcon build --merge-install --packages-select my_tm5_apps`

## Notes

- This package is separate from the TM driver to keep vendor code pristine
- Easy to version control your custom applications
- Independent from TM driver updates

