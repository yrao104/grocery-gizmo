#!/usr/bin/env python3
"""
TM5-700 Robot Controller with AR Tag Pick and Place
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Image as RosImage
from tm_msgs.srv import SetPositions, SetEvent
from std_srvs.srv import SetBool
from cv_bridge import CvBridge
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped, Transform, Vector3, Quaternion, Pose, PoseStamped
from visualization_msgs.msg import MarkerArray
import tf2_ros
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import PointStamped

# MoveIt imports for IK service
try:
    from moveit_msgs.msg import PositionIKRequest, RobotState as RobotStateMsg, Constraints
    from moveit_msgs.srv import GetPositionIK
    MOVEIT_AVAILABLE = True
except ImportError:
    MOVEIT_AVAILABLE = False
    print("MoveIt not available - will use direct TM commands")
import tkinter as tk
from tkinter import ttk
import threading
import time
import math
import numpy as np
import os
from datetime import datetime
import json
import subprocess
import re

# Image processing imports
import cv2
from PIL import Image as PILImage, ImageTk

# Gripper control imports
try:
    from pymodbus.client import ModbusSerialClient
    GRIPPER_AVAILABLE = True
except ImportError:
    GRIPPER_AVAILABLE = False
    print("pymodbus not installed - gripper control disabled")



def auto_detect_camera_devices():
    """
    Auto-detect camera devices by name using v4l2-ctl.
    Returns dict mapping camera names to device numbers.
    """
    device_map = {}
    
    try:
        result = subprocess.run(['v4l2-ctl', '--list-devices'], 
                              capture_output=True, text=True, timeout=5)
        
        if result.returncode != 0:
            return device_map
        
        # Parse output to find devices by name
        lines = result.stdout.split('\n')
        current_device_name = None
        
        for line in lines:
            line = line.strip()
            if not line:
                current_device_name = None
                continue
            
            # Check if this is a device name line (has colon and parentheses)
            if ':' in line and '(' in line:
                current_device_name = line.split('(')[0].strip().rstrip(':')
            # Check if this is a video device path
            elif line.startswith('/dev/video') and current_device_name:
                # Extract device number
                match = re.search(r'/dev/video(\d+)', line)
                if match:
                    device_num = int(match.group(1))
                    
                    # Map known device names to our internal names
                    if 'USB2.0_CAM1' in current_device_name or 'USB2.0_CAM' in current_device_name:
                        if 'worms_eye' not in device_map:  
                            device_map['worms_eye'] = device_num
                    elif 'Brio' in current_device_name:
                        if 'birds_eye' not in device_map:  
                            device_map['birds_eye'] = device_num
        
        return device_map
        
    except Exception as e:
        print(f"Auto-detection failed: {e}")
        return device_map


class RobotJointGUIRecorder(Node):
    def __init__(self):
        super().__init__('robot_joint_gui_recorder')
        
        self.tag_position_pub = self.create_publisher(PointStamped, "/target_pose", 1)
        
        # Joint limits for TM5-700 (in radians)
        self.joint_limits = {
            'joint_1': (-3.14, 3.14),
            'joint_2': (-3.14, 3.14),
            'joint_3': (-2.79, 2.79),
            'joint_4': (-3.14, 3.14),
            'joint_5': (-3.14, 3.14),
            'joint_6': (-3.14, 3.14),
        }
        
        self.joint_names = list(self.joint_limits.keys())
        self.current_positions = None
        self.current_velocities = None
        self.current_efforts = None
        self.target_positions = None
        self.gripper_target = 0
        
        # Homing state
        self.is_homed = False
        self.is_homing = False
        self.joint_states_received = False
        self.zero_tolerance = 0.05
        
        # CV Bridge for ROS image conversion
        self.cv_bridge = CvBridge()
        
        # Multi-camera state (will auto-detect working devices)
        current_time = time.time()
        self.cameras = {
            'camera_0': {'device': None, 'cap': None, 'frame': None, 'depth_frame': None, 'name': 'RealSense RGB', 'type': 'ros2', 'failed': True, 'last_message_time': 0, 'fail_count': 0, 'init_time': current_time},
            'camera_1': {'device': None, 'cap': None, 'frame': None, 'depth_frame': None, 'name': 'RealSense IR', 'type': 'ros2', 'failed': True, 'last_message_time': 0, 'fail_count': 0, 'init_time': current_time},
            'camera_2': {'device': None, 'cap': None, 'frame': None, 'depth_frame': None, 'name': 'Camera 3', 'type': 'v4l2', 'failed': False, 'last_reconnect': 0, 'fail_count': 0, 'frozen_count': 0, 'last_frame_hash': None},
            'camera_3': {'device': None, 'cap': None, 'frame': None, 'depth_frame': None, 'name': 'Camera 4', 'type': 'v4l2', 'failed': False, 'last_reconnect': 0, 'fail_count': 0, 'frozen_count': 0, 'last_frame_hash': None},
        }
        
        # ROS2 RealSense subscriptions to RealSense topics
        self.rs_rgb_sub = self.create_subscription(
            RosImage,
            '/camera/realsense2_camera_node/color/image_raw',
            self.rs_rgb_callback,
            1  
        )
        self.rs_ir_sub = self.create_subscription(
            RosImage,
            '/camera/realsense2_camera_node/infra1/image_rect_raw',
            self.rs_ir_callback,
            1
        )
        self.rs_depth_sub = self.create_subscription(
            RosImage,
            '/camera/realsense2_camera_node/depth/image_rect_raw',
            self.rs_depth_callback,
            1
        )
        
        # V4L2 camera device numbers (for reconnection)
        self.v4l2_devices = {}
        
        # Recording state
        self.is_recording = False
        self.recording_folder = None
        self.video_writers = {}
        self.depth_writers = {} 
        self.recording_start_time = None
        self.frame_count = 0
        self.robot_state_log = []
        
        # Subscribe to joint states
        self.joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )
        
        self.get_logger().info("Multi-camera recorder ready")
        
        # SetPositions service for robot control (non-blocking)
        self.set_positions_client = self.create_client(SetPositions, 'set_positions')
        self.robot_service_available = False
        self.get_logger().info('Robot service client created (will check availability in background)')
        
        # SetEvent service for stop, pause, resume commands
        self.set_event_client = self.create_client(SetEvent, 'set_event')
        self.stop_requested = False  
        
        # AR Tag Detection service client
        self.ar_tag_client = self.create_client(SetBool, 'ar_tag_detection_enable')
        self.ar_tag_enabled = False
        self.ar_tag_ui_callback = None  
        self.get_logger().info('AR Tag detection service client created')
        
        # TF2 Buffer and Listener for AR tag transforms
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # TF Broadcaster for visualizing calculated target positions
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        
        # AR Tag marker subscription
        self.detected_ar_tags = []  
        self.ar_marker_sub = self.create_subscription(
            MarkerArray,
            'ar_tag_markers',
            self.ar_marker_callback,
            10
        )
        
        # MoveIt IK service client
        if MOVEIT_AVAILABLE:
            self.ik_client = self.create_client(GetPositionIK, 'compute_ik')
            self.get_logger().info('MoveIt IK service client created')
        else:
            self.ik_client = None
        
        # Sequence execution state
        self.executing_pick_sequence = False
        self.sequence_step = 0
        
        # Gripper setup
        self.gripper_client = None
        self.gripper_port = '/dev/ttyUSB0'
        self.gripper_device_id = 9
        self.last_gripper_command = 0
        self.gripper_initialized = False
        
        if GRIPPER_AVAILABLE:
            self._init_gripper()
        
        # Motion control profiles (ordered for dropdown)
        self.motion_profiles = {
            'Tele-Op': {
                'velocity': 1.2,
                'acc_time': 0.3,
                'blend_percentage': 5,
                'min_command_gap': 0.0,
                'motion_stable_required': 4,
                'description': 'Tele-operation: no command gap, responsive'
            },
            'Original (Ultra-Safe)': {
                'velocity': 0.8,
                'acc_time': 0.5,
                'blend_percentage': 0,
                'min_command_gap': 0.8,
                'motion_stable_required': 8,
                'description': '100% safe, ~0.4-1.0 Hz'
            },
            'Option 1 (Slightly Faster)': {
                'velocity': 1.0,
                'acc_time': 0.4,
                'blend_percentage': 0,
                'min_command_gap': 0.6,
                'motion_stable_required': 6,
                'description': 'Low risk, ~1.2-1.5 Hz'
            },
            'Option 2 (Moderate)': {
                'velocity': 1.2,
                'acc_time': 0.3,
                'blend_percentage': 5,
                'min_command_gap': 0.5,
                'motion_stable_required': 4,
                'description': 'Medium risk, ~1.5-2.0 Hz'
            },
            'Option 3 (Fast & Smooth)': {
                'velocity': 1.5,
                'acc_time': 0.2,
                'blend_percentage': 10,
                'min_command_gap': 0.3,
                'motion_stable_required': 3,
                'description': 'Higher risk, ~2-3 Hz'
            },
            'Option 4 (Aggressive)': {
                'velocity': 2.0,
                'acc_time': 0.15,
                'blend_percentage': 20,
                'min_command_gap': 0.2,
                'motion_stable_required': 2,
                'description': 'High risk, ~3-5 Hz'
            }
        }
        
        # Command sending control - Start with default Tele-Op 
        self.current_profile = 'Tele-Op'
        self.velocity = 1.2
        self.acc_time = 0.3
        self.blend_percentage = 5
        self.min_command_gap = 0.0
        self.motion_stable_required = 4
        
        self.last_command_time = time.time()
        self.command_interval = 0.05
        self.pending_command = False
        self.last_sent_position = None
        self.command_in_progress = False
        self.motion_threshold = 0.005
        self.motion_stable_count = 0
        
        # Start command sender thread
        self.running = True
        self.command_thread = threading.Thread(target=self._command_sender_loop, daemon=True)
        self.command_thread.start()
        
        # Start robot service monitor thread
        self.robot_monitor_thread = threading.Thread(target=self._robot_service_monitor_loop, daemon=True)
        self.robot_monitor_thread.start()
        
        # Start gripper reconnection thread
        self.gripper_thread = threading.Thread(target=self._gripper_reconnect_loop, daemon=True)
        self.gripper_thread.start()
        
        # Start V4L2 camera reconnection thread
        self.camera_reconnect_thread = threading.Thread(target=self._camera_reconnect_loop, daemon=True)
        self.camera_reconnect_thread.start()    
        self.get_logger().info('Robot GUI Ready')
    
    def apply_motion_profile(self, profile_name):
        """Apply a motion control profile"""
        if profile_name in self.motion_profiles:
            profile = self.motion_profiles[profile_name]
            self.current_profile = profile_name
            self.velocity = profile['velocity']
            self.acc_time = profile['acc_time']
            self.blend_percentage = profile['blend_percentage']
            self.min_command_gap = profile['min_command_gap']
            self.motion_stable_required = profile['motion_stable_required']
            self.get_logger().info(f'Applied profile: {profile_name} - {profile["description"]}')
    
    def rs_rgb_callback(self, msg):
        """Callback for RealSense RGB image topic"""
        try:
            # Convert ROS Image to OpenCV
            cv_image = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            
            # Resize for display
            display_image = cv2.resize(cv_image, (640, 480))
            self.cameras['camera_0']['frame'] = cv2.cvtColor(display_image, cv2.COLOR_BGR2RGB)
            self.cameras['camera_0']['last_message_time'] = time.time()
            self.cameras['camera_0']['failed'] = False
            self.cameras['camera_0']['fail_count'] = 0
            
            # Store full resolution for recording if active
            if self.is_recording:
                if 'camera_0' in self.video_writers:
                    self.video_writers['camera_0'].write(cv_image)
        except Exception as e:
            self.get_logger().warn(f'RGB callback error: {e}')
    
    def rs_ir_callback(self, msg):
        """Callback for RealSense IR image topic"""
        try:
            # Convert ROS Image to OpenCV 
            cv_image = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
            
            # Convert to BGR for display
            ir_bgr = cv2.cvtColor(cv_image, cv2.COLOR_GRAY2BGR)
            self.cameras['camera_1']['frame'] = cv2.cvtColor(ir_bgr, cv2.COLOR_BGR2RGB)
            self.cameras['camera_1']['last_message_time'] = time.time()
            self.cameras['camera_1']['failed'] = False
            self.cameras['camera_1']['fail_count'] = 0
            
            # Store for recording if active
            if self.is_recording:
                if 'camera_1' in self.video_writers:
                    self.video_writers['camera_1'].write(ir_bgr)
        except Exception as e:
            self.get_logger().warn(f'IR callback error: {e}')
    
    def rs_depth_callback(self, msg):
        """Callback for RealSense depth image topic"""
        try:
            # Convert ROS Image to OpenCV
            depth_image = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            
            # Store depth data
            self.cameras['camera_0']['depth_frame'] = depth_image
            self.cameras['camera_1']['depth_frame'] = depth_image
            
            # Save depth data if recording
            if self.is_recording and 'camera_0' in self.depth_writers:
                np.save(f"{self.depth_writers['camera_0']}/depth_{self.frame_count:06d}.npy", depth_image)
        except Exception as e:
            self.get_logger().warn(f'Depth callback error: {e}')
    
    def _init_gripper(self):
        """Initialize Modbus connection to gripper"""
        try:
            self.gripper_client = ModbusSerialClient(
                port=self.gripper_port,
                baudrate=115200,
                bytesize=8,
                parity='N',
                stopbits=1,
                timeout=1
            )
            
            if self.gripper_client.connect():
                self.get_logger().info(f'Gripper connected on {self.gripper_port}')
                self._activate_gripper()
                self.gripper_initialized = True
            else:
                self.get_logger().warn(f'Could not connect to gripper on {self.gripper_port}')
                self.gripper_client = None
        except Exception as e:
            self.get_logger().error(f'Gripper init failed: {e}')
            self.gripper_client = None
    
    def _activate_gripper(self):
        """Activate Robotiq gripper"""
        if not self.gripper_client:
            return
        
        try:
            self.gripper_client.write_registers(
                address=1000,
                values=[0x0000, 0x0000, 0x0000],
                device_id=self.gripper_device_id
            )
            time.sleep(0.05)
            
            self.gripper_client.write_registers(
                address=1000,
                values=[0x0100, 0x0000, 0x0000],
                device_id=self.gripper_device_id
            )
            
            for _ in range(50):
                r = self.gripper_client.read_holding_registers(
                    address=2000,
                    count=1,
                    device_id=self.gripper_device_id
                )
                if not r.isError():
                    gstat = (r.registers[0] >> 8) & 0xFF
                    if gstat == 0x31:
                        self.get_logger().info('Gripper activated')
                        return
                time.sleep(0.05)
            
            self.get_logger().warn('Gripper activation timeout')
        except Exception as e:
            self.get_logger().error(f'Gripper activation failed: {e}')
    
    def _robot_service_monitor_loop(self):
        """Background thread to monitor robot service availability"""
        while self.running:
            try:
                # Check if service is available 
                service_ready = self.set_positions_client.wait_for_service(timeout_sec=0.5)
                
                if service_ready and not self.robot_service_available:
                    self.robot_service_available = True
                    self.get_logger().info('Robot service connected!')
                elif not service_ready and self.robot_service_available:
                    self.robot_service_available = False
                    self.get_logger().warn('Robot service disconnected!')
                
                # Check every 2 seconds
                time.sleep(2.0) 
            except Exception as e:
                self.get_logger().error(f'Robot service monitor error: {e}')
                time.sleep(2.0)
    
    def _gripper_reconnect_loop(self):
        """Background thread to reconnect gripper if disconnected"""
        while self.running:
            try:
                # Only try to reconnect if not currently connected
                if GRIPPER_AVAILABLE and not self.gripper_initialized:
                    self.get_logger().info(f'Attempting to connect gripper on {self.gripper_port}...')
                    self._init_gripper()
                
                # Retry every 5 seconds
                time.sleep(5.0) 
            except Exception as e:
                self.get_logger().error(f'Gripper reconnection error: {e}')
                time.sleep(5.0)
    
    def _camera_reconnect_loop(self):
        """Background thread to reconnect V4L2 cameras if disconnected"""
        while self.running:
            try:
                for key, cam_info in self.cameras.items():
                    # Only process V4L2 cameras that have failed
                    if cam_info['type'] == 'v4l2' and cam_info['failed'] and key in self.v4l2_devices:
                        device_num = self.v4l2_devices[key]
                        
                        try:
                            self.get_logger().info(f'Attempting to reconnect {cam_info["name"]} on /dev/video{device_num}...')
                            
                            # Close old connection if exists
                            if cam_info['cap']:
                                try:
                                    cam_info['cap'].release()
                                except:
                                    pass
                                cam_info['cap'] = None
                            
                            # Attempt to reopen
                            cap = cv2.VideoCapture(device_num, cv2.CAP_V4L2)
                            if cap.isOpened():
                                # Optimize for max FPS with native 1080p + hardware MJPEG
                                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG')) 
                                
                                # Try 1080p first
                                cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
                                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
                                cap.set(cv2.CAP_PROP_FPS, 30)
                                
                                # Verify and fall back if needed
                                actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                                actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                                if actual_w != 1920 or actual_h != 1080:
                                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
                                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
                                    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                                    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                                    if actual_w != 1280 or actual_h != 720:
                                        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                                        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                                
                                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  
                                cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1) 
                                cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)  
                                
                                # Read multiple test frames to ensure stability
                                test_success = False
                                for _ in range(3):
                                    ret, frame = cap.read()
                                    if ret and frame is not None:
                                        test_success = True
                                        break
                                    time.sleep(0.1)
                                
                                if test_success:
                                    cam_info['cap'] = cap
                                    cam_info['failed'] = False
                                    cam_info['fail_count'] = 0
                                    cam_info['frozen_count'] = 0
                                    cam_info['last_frame_hash'] = hash(frame.tobytes())
                                    # Use test frame immediately
                                    cam_info['frame'] = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                                    self.get_logger().info(f'{cam_info["name"]} reconnected!')
                                else:
                                    cap.release()
                            else:
                                if cap:
                                    cap.release()
                        except Exception as e:
                            pass  
                
                # Check every 5 seconds
                time.sleep(5.0)
            except Exception as e:
                self.get_logger().error(f'Camera reconnection thread error: {e}')
                time.sleep(5.0)
    
    def init_cameras(self):
        """Initialize cameras: RealSense via ROS2 topics, USB cameras via V4L2"""
        self.get_logger().info('Initializing cameras...')
        self.get_logger().info('RealSense RGB & IR subscribed to ROS2 topics')
        self.get_logger().info('  Make sure realsense2_camera node is running!')
        self.cameras['camera_0']['cap'] = 'ros2'  
        self.cameras['camera_1']['cap'] = 'ros2' 
        
        # Initialize USB cameras via V4L2 (Camera 2 & 3)
        # Auto-detect camera devices by name
        self.get_logger().info('Auto-detecting USB cameras...')
        detected_devices = auto_detect_camera_devices()
        
        # Default fallback device numbers in case auto-detection fails
        default_devices = {
            'worms_eye': 16,
            'birds_eye': 18
        }
        
        # Use detected devices or fall back to defaults
        worms_eye_dev = detected_devices.get('worms_eye', default_devices['worms_eye'])
        birds_eye_dev = detected_devices.get('birds_eye', default_devices['birds_eye'])
        
        if 'worms_eye' in detected_devices:
            self.get_logger().info(f'Auto-detected Worms Eye at /dev/video{worms_eye_dev}')
        else:
            self.get_logger().warn(f'Worms Eye not auto-detected, using default /dev/video{worms_eye_dev}')
        
        if 'birds_eye' in detected_devices:
            self.get_logger().info(f'Auto-detected Birds Eye at /dev/video{birds_eye_dev}')
        else:
            self.get_logger().warn(f'Birds Eye not auto-detected, using default /dev/video{birds_eye_dev}')
        
        v4l2_assignments = {
            'camera_2': (worms_eye_dev, 'Worms Eye (USB2.0_CAM1)'),
            'camera_3': (birds_eye_dev, 'Birds Eye (Brio)')
        }
        
        for key, (device_num, cam_name) in v4l2_assignments.items():
            # Always store device number for reconnection attempts
            self.v4l2_devices[key] = device_num
            self.cameras[key]['name'] = f'{cam_name} (video{device_num})'
            
            cap = None
            try:
                self.get_logger().info(f'Opening {cam_name} at /dev/video{device_num}...')
                cap = cv2.VideoCapture(device_num, cv2.CAP_V4L2)
                
                if cap.isOpened():
                    # Optimize for max FPS with native 1080p resolution + hardware MJPEG
                    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG')) 
                    
                    # Try 1080p first (max quality)
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
                    cap.set(cv2.CAP_PROP_FPS, 30)
                    
                    # Verify what was actually set
                    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                    
                    # If camera doesn't support 1080p, fall back to 720p, then 480p
                    if actual_w != 1920 or actual_h != 1080:
                        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
                        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
                        actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                        actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                        if actual_w != 1280 or actual_h != 720:
                            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                    
                    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  
                    cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)  
                    cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)  
                    
                    ret, frame = cap.read()
                    if ret and frame is not None:
                        self.cameras[key]['device'] = device_num
                        self.cameras[key]['cap'] = cap
                        self.cameras[key]['failed'] = False
                        self.get_logger().info(f'{cam_name}: /dev/video{device_num} ({frame.shape[1]}x{frame.shape[0]})')
                    else:
                        self.get_logger().warn(f'{cam_name}: Cannot read frame (will retry)')
                        self.cameras[key]['failed'] = True
                        cap.release()
                else:
                    self.get_logger().warn(f'{cam_name}: Cannot open /dev/video{device_num} (will retry)')
                    self.cameras[key]['failed'] = True
                    if cap is not None:
                        cap.release()
            except Exception as e:
                self.get_logger().warn(f'{cam_name}: Error - {e} (will retry)')
                self.cameras[key]['failed'] = True
                if cap is not None:
                    try:
                        cap.release()
                    except:
                        pass
        
        # Count successfully initialized cameras
        working_devices = [(self.cameras[k]['device'], self.cameras[k]['cap']) 
                          for k in self.cameras.keys() 
                          if self.cameras[k]['cap'] is not None]
        
        num_cameras = len(working_devices)
        if num_cameras == 0:
            self.get_logger().error('No working cameras found! Make sure no other program is using them.')
        else:
            self.get_logger().info(f'Initialized {num_cameras} camera(s) successfully')
        
        # Initialize last reconnection timestamps for USB cameras to prevent immediate retries
        current_time = time.time()
        for cam_info in self.cameras.values():
            if cam_info['type'] == 'v4l2':
                cam_info['last_reconnect'] = current_time
        
        # Start camera update thread
        self.camera_thread = threading.Thread(target=self._camera_update_loop, daemon=True)
        self.camera_thread.start()
    
    def _capture_single_camera(self, key, cam_info):
        """Capture a single frame from one V4L2 camera (called in parallel)"""
        if cam_info['type'] != 'v4l2' or not cam_info['cap']:
            return 0
        
        try:
            # Use read() for disconnection detection
            ret, frame = cam_info['cap'].read()
            if ret and frame is not None:
                # Fast frozen-frame detection (only when not recording)
                is_frozen = False
                if not self.is_recording and cam_info.get('last_frame') is not None:
                    h, w = frame.shape[:2]
                    sample_points = [
                        (0, 0), (w//2, 0), (w-1, 0),
                        (0, h//2), (w//2, h//2), (w-1, h//2),
                        (0, h-1), (w//2, h-1), (w-1, h-1)
                    ]
                    matches = sum(1 for x, y in sample_points 
                                if (frame[y, x] == cam_info['last_frame'][y, x]).all())
                    is_frozen = matches >= 8
                
                if is_frozen:
                    cam_info['frozen_count'] += 1
                    if cam_info['frozen_count'] == 1:
                        cam_info['frame'] = None
                    if cam_info['frozen_count'] >= 10 and not cam_info['failed']:
                        self.get_logger().warn(f'{cam_info["name"]} frozen (disconnected)')
                        cam_info['failed'] = True
                    return 0
                else:
                    cam_info['frame'] = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                    cam_info['last_frame'] = frame.copy() if not self.is_recording else None
                    cam_info['failed'] = False
                    cam_info['fail_count'] = 0
                    cam_info['frozen_count'] = 0
                    
                    # If recording, write frame
                    if self.is_recording:
                        if key in self.video_writers:
                            self.video_writers[key].write(frame)
                    return 1
            else:
                cam_info['fail_count'] += 1
                if cam_info['frame'] is not None:
                    cam_info['frame'] = None
                if cam_info['fail_count'] >= 5 and not cam_info['failed']:
                    cam_info['failed'] = True
                return 0
        except Exception as e:
            if not cam_info['failed']:
                self.get_logger().error(f'Camera read error on {cam_info["name"]}: {e}')
                cam_info['failed'] = True
            return 0
    
    def _camera_update_loop(self):
        """Continuously update camera frames (parallel V4L2 capture, RealSense via ROS2)"""
        from concurrent.futures import ThreadPoolExecutor
        import threading
        
        frame_counter = 0
        executor = ThreadPoolExecutor(max_workers=4)  
        
        while rclpy.ok() and self.running:
            frames_this_cycle = 0
            
            # Check RealSense status (messages received via callbacks)
            current_time = time.time()
            for key in ['camera_0', 'camera_1']:
                cam_info = self.cameras[key]
                if cam_info['type'] == 'ros2':
                    if cam_info['last_message_time'] > 0:
                        time_since_msg = current_time - cam_info['last_message_time']
                        if time_since_msg < 1.0:
                            if cam_info['frame'] is not None:
                                frames_this_cycle += 1
                            cam_info['failed'] = False
                        else:
                            if not cam_info['failed']:
                                self.get_logger().warn(f'{cam_info["name"]} - no messages for {time_since_msg:.1f}s')
                                cam_info['failed'] = True
                                cam_info['frame'] = None
                    else:
                        if current_time - cam_info.get('init_time', current_time) > 3.0 and not cam_info['failed']:
                            self.get_logger().warn(f'{cam_info["name"]} - waiting for ROS2 messages...')
                            cam_info['failed'] = True
            
            # Update V4L2 cameras IN PARALLEL
            v4l2_cameras = [(k, v) for k, v in self.cameras.items() if v['type'] == 'v4l2' and v['cap']]
            if v4l2_cameras:
                # Submit all camera captures in parallel
                futures = [executor.submit(self._capture_single_camera, key, cam_info) 
                          for key, cam_info in v4l2_cameras]
                # Wait for all to complete and count frames
                for future in futures:
                    try:
                        frames_this_cycle += future.result(timeout=0.05)  
                    except Exception as e:
                        pass 
            
            # Log robot state if recording (once per cycle, not per camera)
            if self.is_recording and frames_this_cycle > 0:
                self._log_robot_state()
                self.frame_count += 1
            
            # Debug log every 10 seconds
            frame_counter += 1
            if frame_counter % 1000 == 0:
                self.get_logger().info(f'Camera thread alive - captured {frames_this_cycle} frames this cycle')
            
            time.sleep(1/100)  # 100 Hz update rate for max USB camera FPS
    
    def _log_robot_state(self):
        """Log current robot state to memory"""
        if self.current_positions is not None:
            timestamp = time.time() - self.recording_start_time
            state = {
                'timestamp': timestamp,
                'frame_number': self.frame_count,
                'joint_positions': list(self.current_positions),
                'joint_velocities': list(self.current_velocities) if self.current_velocities else [0]*6,
                'joint_efforts': list(self.current_efforts) if self.current_efforts else [0]*6,
                'gripper_position': self.gripper_target,
            }
            self.robot_state_log.append(state)
    
    def start_recording(self):
        """Start recording all available camera streams + robot state + depth data"""
        if self.is_recording:
            self.get_logger().warn('Already recording!')
            return
        
        # Check if any cameras are available
        available_cameras = []
        for key, cam in self.cameras.items():
            if cam['type'] == 'ros2' and not cam['failed']:
                available_cameras.append(key)
            elif cam['type'] == 'v4l2' and cam['cap'] and hasattr(cam['cap'], 'isOpened') and cam['cap'].isOpened():
                available_cameras.append(key)
        
        if not available_cameras:
            self.get_logger().error('No cameras available for recording!')
            return
        
        # Create timestamped folder
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.recording_folder = os.path.expanduser(f'~/robot_recordings/{timestamp}')
        os.makedirs(self.recording_folder, exist_ok=True)
        
        # Initialize video writers for each working camera
        fourcc = cv2.VideoWriter_fourcc(*'XVID')
        for key in available_cameras:
            cam_info = self.cameras[key]
            
            # Determine resolution based on camera type
            if cam_info['type'] == 'ros2':
                if key == 'camera_0':  
                    resolution = (1280, 720)
                else:  
                    resolution = (640, 480)
                    
                # Create depth data folder for RealSense
                depth_folder = os.path.join(self.recording_folder, f'{key}_depth')
                os.makedirs(depth_folder, exist_ok=True)
                self.depth_writers[key] = depth_folder
                self.get_logger().info(f'Depth data folder: {depth_folder}')
            else:  # V4L2 cameras
                resolution = (640, 480)
            
            filename = os.path.join(self.recording_folder, f'{key}.avi')
            writer = cv2.VideoWriter(filename, fourcc, 30.0, resolution)
            if writer.isOpened():
                self.video_writers[key] = writer
                self.get_logger().info(f'Recording {cam_info["name"]} to {filename} @ {resolution}')
            else:
                self.get_logger().error(f'✗ Failed to create video writer for {key}')
        
        # Reset state
        self.frame_count = 0
        self.robot_state_log = []
        self.recording_start_time = time.time()
        self.is_recording = True
        
        self.get_logger().info(f'Recording started: {self.recording_folder} ({len(self.video_writers)} cameras, {len(self.depth_writers)} depth streams)')
    
    def stop_recording(self):
        """Stop recording and save all data"""
        if not self.is_recording:
            self.get_logger().warn('Not currently recording!')
            return
        
        self.is_recording = False
        
        # Close video writers
        for key, writer in self.video_writers.items():
            writer.release()
        self.video_writers.clear()
        
        # Clear depth writers
        self.depth_writers.clear()
        
        # Save robot state log as JSON
        if self.recording_folder:
            state_file = os.path.join(self.recording_folder, 'robot_states.json')
            with open(state_file, 'w') as f:
                json.dump(self.robot_state_log, f, indent=2)
            
            # Save recording metadata
            metadata = {
                'timestamp': datetime.now().isoformat(),
                'duration_seconds': time.time() - self.recording_start_time,
                'total_frames': self.frame_count,
                'cameras': {k: {'device': v['device'], 'name': v['name'], 'type': v['type']} for k, v in self.cameras.items()},
                'joint_names': self.joint_names,
                'depth_data_available': len([k for k in self.cameras.keys() if self.cameras[k]['type'] == 'ros2']) > 0,
            }
            meta_file = os.path.join(self.recording_folder, 'metadata.json')
            with open(meta_file, 'w') as f:
                json.dump(metadata, f, indent=2)
        
        self.get_logger().info(f' Recording stopped: {self.frame_count} frames saved to {self.recording_folder}')
    
    def cleanup_cameras(self):
        """Release all camera resources (safe to call multiple times)"""
        print('RealSense handled by ROS2 driver (no cleanup needed)')
        
        # Release V4L2 cameras - be very careful with already-disconnected ones
        for key, cam_info in self.cameras.items():
            if cam_info['type'] == 'v4l2' and cam_info['cap']:
                try:
                    # Only try to release if camera is NOT marked as failed
                    if not cam_info['failed']:
                        try:
                            if hasattr(cam_info['cap'], 'isOpened') and cam_info['cap'].isOpened():
                                cam_info['cap'].release()
                        except:
                            pass 
                    cam_info['cap'] = None
                except:
                    pass
    
    def joint_state_callback(self, msg):
        """Update current joint positions, velocities, and efforts"""
        if self.current_positions is None:
            self.current_positions = [0.0] * 6
            self.current_velocities = [0.0] * 6
            self.current_efforts = [0.0] * 6
            self.target_positions = [0.0] * 6
            self.previous_positions = [0.0] * 6
        
        self.previous_positions = self.current_positions.copy()
        
        for i, name in enumerate(self.joint_names):
            if name in msg.name:
                idx = msg.name.index(name)
                self.current_positions[i] = msg.position[idx]
                
                if len(msg.velocity) > idx:
                    self.current_velocities[i] = msg.velocity[idx]
                
                if len(msg.effort) > idx:
                    self.current_efforts[i] = msg.effort[idx]
        
        if not self.joint_states_received:
            self.joint_states_received = True
            self.get_logger().info('Joint states received. Robot ready (auto-home disabled).')
            self.is_homed = True
            # Sync target positions with current robot position
            self.target_positions = self.current_positions.copy()
            current_deg = [f"{p*180/3.14159:.1f}°" for p in self.current_positions]
            self.get_logger().info(f'Initial robot position: {current_deg}')
    
    def _is_at_zero(self):
        """Check if robot is at zero position"""
        for pos in self.current_positions:
            if abs(pos) > self.zero_tolerance:
                return False
        return True
    
    def _is_robot_moving(self):
        """Check if robot is currently moving"""
        if self.current_positions is None or self.previous_positions is None:
            self.motion_stable_count = 0
            return True
        
        is_moving = False
        for i in range(6):
            if abs(self.current_positions[i] - self.previous_positions[i]) > self.motion_threshold:
                is_moving = True
                break
        
        if is_moving:
            self.motion_stable_count = 0
            return True
        else:
            self.motion_stable_count += 1
            return self.motion_stable_count < self.motion_stable_required
    
    def _check_and_home(self):
        """Check if at zero and home if needed"""
        time.sleep(0.5)
        
        if self._is_at_zero():
            self.get_logger().info('Robot already at zero position!')
            self.is_homed = True
            return
        
        current_deg = [f"{p*180/3.14159:.1f}°" for p in self.current_positions]
        self.get_logger().info(f'Robot not at zero. Current: {current_deg}')
        self.get_logger().info('Homing to zero position...')
        
        self.is_homing = True
        
        req = SetPositions.Request()
        req.motion_type = SetPositions.Request.PTP_J
        req.positions = [0.0] * 6
        req.velocity = 0.8
        req.acc_time = 0.5
        req.blend_percentage = 0
        req.fine_goal = True
        
        try:
            future = self.set_positions_client.call_async(req)
            future.add_done_callback(self._homing_callback)
            self.get_logger().info('Homing command sent. Monitoring position...')
            threading.Thread(target=self._monitor_homing_completion, daemon=True).start()
        except Exception as e:
            self.get_logger().error(f'Homing failed: {e}')
            self.is_homing = False
    
    def _homing_callback(self, future):
        """Callback when homing command completes"""
        try:
            result = future.result()
            if result and result.ok:
                self.get_logger().info('Homing command accepted')
            else:
                self.get_logger().error('Homing command rejected!')
                self.is_homing = False
        except Exception as e:
            self.get_logger().error(f'Homing callback error: {e}')
            self.is_homing = False
    
    def _monitor_homing_completion(self):
        """Monitor when robot reaches zero position"""
        timeout = 10.0
        start_time = time.time()
        time.sleep(0.5)
        
        while time.time() - start_time < timeout:
            if self._is_at_zero():
                self.get_logger().info('Homing complete! Robot at zero position.')
                self.is_homed = True
                self.target_positions = [0.0] * 6
                self.is_homing = False
                return
            time.sleep(0.1)
        
        self.get_logger().warn('Homing timeout - robot may not be at zero yet')
        self.is_homed = True
        self.target_positions = [0.0] * 6
        self.is_homing = False
    
    def set_joint_target(self, joint_idx, value):
        """Set target position for a joint (manual slider control)"""
        if not self.is_homed or self.target_positions is None:
            return
        self.target_positions[joint_idx] = value
        self.pending_command = True
    
    def set_gripper_target(self, value):
        """Set target position for gripper (manual slider control)"""
        self.gripper_target = int(value)
        self._send_gripper_command(self.gripper_target)
    
    def _send_gripper_command(self, rpr):
        """Send command to gripper via Modbus"""
        if not self.gripper_client or not self.gripper_initialized:
            return
        
        if rpr == self.last_gripper_command:
            return
        
        self.last_gripper_command = rpr
        
        try:
            action = 0x0900
            rpr_reg = (0x00 << 8) | (rpr & 0xFF)
            # Speed and force: (speed << 8) | force (each 0-255)
            # Currently: 255 speed (max), 255 force (max)
            gripper_speed = 255  
            gripper_force = 255  
            speed_force = (gripper_speed << 8) | gripper_force
            
            self.gripper_client.write_registers(
                address=1000,
                values=[action, rpr_reg, speed_force],
                device_id=self.gripper_device_id
            )
        except Exception as e:
            # Gripper disconnected - mark as uninitialized to stop spam
            self.gripper_initialized = False
            self.get_logger().warn(f'Gripper disconnected: {e}')
            if self.gripper_client:
                try:
                    self.gripper_client.close()
                except:
                    pass
                self.gripper_client = None
    
    def _command_sender_loop(self):
        """Background thread that sends commands"""
        while self.running:
            current_time = time.time()
            time_since_last = current_time - self.last_command_time
            
            if (self.pending_command and 
                not self._is_robot_moving() and 
                time_since_last >= max(self.min_command_gap, self.command_interval)):
                
                self.command_in_progress = True
                self._send_ptp_command(self.target_positions)
                self.pending_command = False
                self.last_command_time = current_time
                self.motion_stable_count = 0
                self.command_in_progress = False
            
            time.sleep(0.05)
    
    def _send_ptp_command(self, positions, vel_percent=100, acc_time=0.2, blend_percent=80):
        """Send direct PTP position command using current profile settings"""
        if self.current_positions is None:
            return False
        
        # Check if robot service is available
        if not self.robot_service_available:
            return False
        
        if self.last_sent_position is not None:
            if all(abs(positions[i] - self.last_sent_position[i]) < 0.001 for i in range(6)):
                return True
        
        req = SetPositions.Request()
        req.motion_type = SetPositions.Request.PTP_J
        req.positions = list(positions)
        req.velocity = self.velocity  
        req.acc_time = self.acc_time  
        req.blend_percentage = self.blend_percentage  
        req.fine_goal = (self.blend_percentage == 0)  
        
        try:
            self.set_positions_client.call_async(req)
            self.last_sent_position = list(positions)
            return True
        except Exception as e:
            self.get_logger().error(f'SetPositions command failed: {e}')
            return False
    
    def _send_joint_position_direct(self, positions, velocity=0.3, acc_time=0.5, blend_percentage=0, fine_goal=True):
        """
        Send joint position command using the exact format that works:
        ros2 service call /set_positions tm_msgs/srv/SetPositions 
        "{motion_type: 1, positions: [...], velocity: 0.3, acc_time: 0.5, blend_percentage: 0, fine_goal: true}"
        
        Args:
            positions: List of 6 joint angles in radians
            velocity: Motion velocity in rad/s (default 0.3)
            acc_time: Acceleration time in SECONDS (default 0.5)
            blend_percentage: Blend percentage 0-100 (default 0 for precise positioning)
            fine_goal: Whether to use fine goal mode (default True)
        
        Returns:
            True if command was sent successfully
        """
        if not self.robot_service_available:
            self.get_logger().error('Robot service not available')
            return False
        
        req = SetPositions.Request()
        req.motion_type = 1  # PTP_J - Point-to-point in joint space
        req.positions = list(positions)
        req.velocity = float(velocity)
        req.acc_time = float(acc_time)  # In SECONDS
        req.blend_percentage = int(blend_percentage)
        req.fine_goal = bool(fine_goal)
        
        try:
            self.get_logger().info(f'Sending PTP_J command: positions={[f"{p:.3f}" for p in positions]}, vel={velocity}, acc_time={acc_time}s')
            future = self.set_positions_client.call_async(req)
            
            # Wait for future to complete without using spin_until_future_complete
            # (avoids threading conflict when called from background thread)
            timeout = 2.0
            start = time.time()
            while not future.done() and (time.time() - start) < timeout:
                time.sleep(0.05)
            
            if future.done() and future.result() is not None:
                self.get_logger().info(f'Command accepted: ok={future.result().ok}')
                return future.result().ok
            else:
                self.get_logger().warn('Command sent (async) - proceeding without confirmation')
                return True  # Command was sent, motion will be verified by velocity check
        except Exception as e:
            self.get_logger().error(f'SetPositions command failed: {e}')
            return False
    
    def _wait_for_motion_complete(self, timeout_sec=15.0, velocity_threshold=0.01):
        """
        Wait for robot motion to complete by monitoring joint velocities.
        
        Args:
            timeout_sec: Maximum time to wait
            velocity_threshold: Velocity below which motion is considered stopped
        
        Returns:
            True if motion completed, False if timeout
        """
        start_time = time.time()
        time.sleep(0.5)  
        
        while (time.time() - start_time) < timeout_sec:
            if self.current_velocities:
                if all(abs(v) < velocity_threshold for v in self.current_velocities):
                    self.get_logger().info('Motion complete (velocities near zero)')
                    return True
            time.sleep(0.1)
        
        self.get_logger().warn(f'Motion timeout after {timeout_sec}s')
        return False
    
    def _euler_to_quaternion(self, roll, pitch, yaw):
        """Convert Euler angles (RPY) to quaternion (x, y, z, w)"""
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)
        
        qw = cr * cp * cy + sr * sp * sy
        qx = sr * cp * cy - cr * sp * sy
        qy = cr * sp * cy + sr * cp * sy
        qz = cr * cp * sy - sr * sp * cy
        
        return qx, qy, qz, qw
    
    def _publish_target_tf(self, frame_name, pose_dict):
        """
        Publish a TF frame to visualize a target position in RViz.
        
        Args:
            frame_name: Name of the TF frame (e.g., 'placement_target')
            pose_dict: Dict with keys 'x', 'y', 'z', 'roll', 'pitch', 'yaw'
        """
        try:
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = 'base'
            t.child_frame_id = frame_name
            
            t.transform.translation.x = pose_dict['x']
            t.transform.translation.y = pose_dict['y']
            t.transform.translation.z = pose_dict['z']
            
            qx, qy, qz, qw = self._euler_to_quaternion(
                pose_dict['roll'], pose_dict['pitch'], pose_dict['yaw']
            )
            t.transform.rotation.x = qx
            t.transform.rotation.y = qy
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            
            self.tf_broadcaster.sendTransform(t)
            self.get_logger().info(f'Published TF frame: {frame_name} at ({pose_dict["x"]:.3f}, {pose_dict["y"]:.3f}, {pose_dict["z"]:.3f})')
            
        except Exception as e:
            self.get_logger().error(f'Failed to publish TF frame {frame_name}: {e}')
    
    def _move_to_joint_position(self, positions, timeout_sec=15.0):
        """
        Move to a joint position using the same mechanism as "Go to Zero" button.
        Uses pending_command flag which is handled by the background command sender thread.
        This avoids threading conflicts with ROS2 executors.
        
        Args:
            positions: List of 6 joint angles in radians
            timeout_sec: Maximum time to wait for motion completion
        
        Returns:
            True if motion completed, False if timeout
        """
        if not self.robot_service_available:
            self.get_logger().error('Robot service not available')
            return False
        
        # Log the target position
        joint_deg = [f"{p*180/3.14159:.1f}°" for p in positions]
        self.get_logger().info(f'Moving to: {joint_deg}')
        
        # Set target position and trigger command (same as go_to_zero button)
        self.target_positions = list(positions)
        self.pending_command = True
        
        # Wait for motion to complete
        return self._wait_for_motion_complete(timeout_sec=timeout_sec)
    
    def _send_cartesian_position_direct(self, x, y, z, rx, ry, rz, velocity=0.1, acc_time_ms=300, blend_percentage=0, fine_goal=True):
        """
        Send Cartesian position command using PTP_T motion type.
        Uses the same service call format that works:
        ros2 service call /set_positions tm_msgs/srv/SetPositions 
        "{motion_type: 2, positions: [x, y, z, rx, ry, rz], velocity: 0.1, acc_time: 300, blend_percentage: 0, fine_goal: true}"
        
        Args:
            x, y, z: Position in meters
            rx, ry, rz: Orientation in radians
            velocity: Motion velocity in m/s (default 0.1)
            acc_time_ms: Acceleration time in milliseconds (default 300)
            blend_percentage: Blend percentage 0-100 (default 0)
            fine_goal: Whether to use fine goal mode (default True)
        
        Returns:
            True if command was sent successfully
        """
        if not self.robot_service_available:
            self.get_logger().error('Robot service not available')
            return False
        
        req = SetPositions.Request()
        req.motion_type = 2  
        req.positions = [float(x), float(y), float(z), float(rx), float(ry), float(rz)]
        req.velocity = float(velocity)
        req.acc_time = float(acc_time_ms) 
        req.blend_percentage = int(blend_percentage)
        req.fine_goal = bool(fine_goal)
        
        try:
            self.get_logger().info(
                f'Sending PTP_T command: pos=({x:.3f}, {y:.3f}, {z:.3f})m, '
                f'rot=({math.degrees(rx):.1f}°, {math.degrees(ry):.1f}°, {math.degrees(rz):.1f}°), '
                f'vel={velocity}m/s'
            )
            future = self.set_positions_client.call_async(req)
            # Wait for response with timeout
            rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
            if future.result() is not None:
                self.get_logger().info(f'Cartesian command accepted: ok={future.result().ok}')
                return future.result().ok
            else:
                self.get_logger().warn('Cartesian command sent but no response received')
                return True  
        except Exception as e:
            self.get_logger().error(f'Cartesian command failed: {e}')
            return False
    
    def _compute_ik_sync(self, x, y, z, roll, pitch, yaw, timeout=5.0):
        """
        Use MoveIt's IK service to compute joint angles for a Cartesian pose
        
        Args:
            x, y, z: Position in meters
            roll, pitch, yaw: Orientation in radians
            timeout: Service call timeout in seconds
            
        Returns:
            list of 6 joint angles if successful, None otherwise
        """
        if not MOVEIT_AVAILABLE or not self.ik_client:
            self.get_logger().error('MoveIt IK not available')
            return None
        
        if not self.ik_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error('IK service not available - make sure MoveIt is running')
            return None
        
        # Create IK request
        ik_request = PositionIKRequest()
        ik_request.group_name = 'tmr_arm' 
        ik_request.avoid_collisions = False  
        ik_request.timeout.sec = int(timeout)
        ik_request.timeout.nanosec = int((timeout % 1) * 1e9)
        
        # Set target pose
        ik_request.pose_stamped.header.frame_id = 'base'
        ik_request.pose_stamped.pose.position.x = x
        ik_request.pose_stamped.pose.position.y = y
        ik_request.pose_stamped.pose.position.z = z
        
        # Convert RPY to quaternion (using manual conversion)
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)
        
        qw = cr * cp * cy + sr * sp * sy
        qx = sr * cp * cy - cr * sp * sy
        qy = cr * sp * cy + sr * cp * sy
        qz = cr * cp * sy - sr * sp * cy
        
        ik_request.pose_stamped.pose.orientation.x = qx
        ik_request.pose_stamped.pose.orientation.y = qy
        ik_request.pose_stamped.pose.orientation.z = qz
        ik_request.pose_stamped.pose.orientation.w = qw
        
        # Set robot state (current position as seed)
        if self.current_positions:
            ik_request.robot_state.joint_state.name = self.joint_names
            ik_request.robot_state.joint_state.position = self.current_positions
        
        try:
            # Call IK service synchronously using blocking call
            req = GetPositionIK.Request()
            req.ik_request = ik_request
            
            # Wait for response (blocking call, no timeout parameter)
            response = self.ik_client.call(req)
            
            if response is not None:
                if response.error_code.val == 1: 
                    joint_angles = list(response.solution.joint_state.position[:6])
                    self.get_logger().info(f'IK solution found: {[f"{j*180/3.14159:.1f}°" for j in joint_angles]}')
                    return joint_angles
                else:
                    self.get_logger().error(f'IK failed with error code: {response.error_code.val}')
                    return None
            else:
                self.get_logger().error('IK service returned None')
                return None
                
        except Exception as e:
            self.get_logger().error(f'IK computation error: {e}')
            import traceback
            traceback.print_exc()
            return None
    
    def _send_cartesian_command(self, x, y, z, roll, pitch, yaw, velocity=0.1, acc_time=0.5):
        """
        Move to Cartesian pose using MoveIt IK + reliable PTP_J motion
        (Cartesian PTP_T commands cause TM controller errors)
        
        Args:
            x, y, z: Position in meters
            roll, pitch, yaw: Orientation in radians
            velocity: Motion velocity
            acc_time: Acceleration time in seconds
        """
        if not self.robot_service_available:
            self.get_logger().error('Robot service not available')
            return False
        
        # Use MoveIt IK to compute joint angles for target Cartesian pose
        self.get_logger().info(f'Computing IK for Cartesian pose:')
        self.get_logger().info(f'  Position: X={x:.3f}m, Y={y:.3f}m, Z={z:.3f}m')
        self.get_logger().info(f'  Orientation: Roll={roll*180/3.14159:.1f}°, Pitch={pitch*180/3.14159:.1f}°, Yaw={yaw*180/3.14159:.1f}°')
        
        joint_angles = self._compute_ik_sync(x, y, z, roll, pitch, yaw, timeout=5.0)
        
        if joint_angles is None:
            self.get_logger().error('IK failed - target pose is unreachable')
            return False
        
        # Use reliable PTP_J (joint space) motion - avoids controller errors
        self.get_logger().info(f'IK solution found, moving via PTP_J (joint space)')
        self.target_positions = joint_angles
        self.pending_command = True
        
        return True
    
    def ar_marker_callback(self, msg):
        """Callback for AR tag marker array - tracks detected tags and publishes positions"""
        self.detected_ar_tags = []
        
        for marker in msg.markers:
            # Store marker ID
            self.detected_ar_tags.append(marker.id)
            
            # Extract position from marker
            x = marker.pose.position.x
            y = marker.pose.position.y
            z = marker.pose.position.z
            
            self.get_logger().info(
                f'AR Marker {marker.id}: pos=({x:.3f}, {y:.3f}, {z:.3f}m) in {marker.header.frame_id}',
                throttle_duration_sec=1.0
            )
            
            # For marker 5 (placement marker), publish placement_target TF for visualization
            if marker.id == 5:
                self._publish_placement_target_for_marker(marker.id)
    
    def _publish_placement_target_for_marker(self, marker_id):
        """
        Look up marker transform and publish placement_target TF for visualization.
        Called whenever marker 5 is detected so user can see placement target in RViz.
        Uses AR tag's Z axis (blue axis) direction for the 2ft offset.
        """
        try:
            # Look up transform from base to the AR marker
            transform = self.tf_buffer.lookup_transform(
                'base',
                f'ar_marker_{marker_id}',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1)
            )
            
            # Get tag position in base frame
            tag_x = transform.transform.translation.x
            tag_y = transform.transform.translation.y
            tag_z = transform.transform.translation.z
            
            # Get tag orientation (quaternion)
            qx = transform.transform.rotation.x
            qy = transform.transform.rotation.y
            qz = transform.transform.rotation.z
            qw = transform.transform.rotation.w
            
            # Extract AR tag's Z axis (blue axis) from quaternion (direction tag is facing)
            tag_z_axis_x = 2 * (qx * qz + qw * qy)
            tag_z_axis_y = 2 * (qy * qz - qw * qx)
            tag_z_axis_z = 1 - 2 * (qx * qx + qy * qy)
            
            # Calculate placement position: 2ft along AR tag's Z axis
            placement_distance = 0.6096  
            target_x = tag_x + placement_distance * tag_z_axis_x
            target_y = tag_y + placement_distance * tag_z_axis_y
            target_z = tag_z + placement_distance * tag_z_axis_z
            
            # Calculate yaw to face toward the tag from the placement position
            # Direction from placement position back to tag
            dx = tag_x - target_x
            dy = tag_y - target_y
            yaw_to_face_tag = math.atan2(dy, dx)
            
            # Publish the placement_target TF frame
            pose_dict = {
                'x': target_x,
                'y': target_y,
                'z': target_z,
                'roll': 1.5708,   
                'pitch': 0.0,
                'yaw': yaw_to_face_tag + 1.5708  
            }
            self._publish_target_tf('placement_target', pose_dict)
            
            self.get_logger().info(
                f'Placement target: ({target_x:.3f}, {target_y:.3f}, {target_z:.3f})m - 2ft along tag Z axis',
                throttle_duration_sec=2.0
            )
            
        except Exception as e:
            self.get_logger().warn(f'Could not publish placement_target TF: {e}', throttle_duration_sec=5.0)
    
    def enable_ar_tag_detection(self, enable):
        """Enable or disable AR tag detection via service call"""
        if not self.ar_tag_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('AR tag detection service not available')
            return False
        
        request = SetBool.Request()
        request.data = enable
        
        try:
            future = self.ar_tag_client.call_async(request)
            future.add_done_callback(lambda f: self._ar_tag_callback(f, enable))
            return True
        except Exception as e:
            self.get_logger().error(f'Failed to call AR tag service: {e}')
            return False
    
    def _ar_tag_callback(self, future, enable):
        """Callback for AR tag detection service"""
        try:
            response = future.result()
            if response.success:
                self.ar_tag_enabled = enable
                status = 'ENABLED' if enable else 'DISABLED'
                self.get_logger().info(f'AR Tag Detection {status}')
                # Update UI if callback is set
                if self.ar_tag_ui_callback:
                    self.ar_tag_ui_callback(enable)
            else:
                self.get_logger().error(f'AR tag service failed: {response.message}')
        except Exception as e:
            self.get_logger().error(f'AR tag callback error: {e}')
    
    def find_nearest_ar_tag(self):
        """Find the nearest AR tag from the camera (filters out false detections)"""
        if not self.detected_ar_tags:
            self.get_logger().warn('No AR tags detected')
            return None
        
        # Filter out known false detection IDs (e.g. marker 17)
        IGNORED_MARKER_IDS = {17}  
        MAX_HORIZONTAL_REACH = 0.70  
        
        nearest_tag = None
        min_distance = float('inf')
        
        for tag_id in self.detected_ar_tags:
            # Skip known false detection markers
            if tag_id in IGNORED_MARKER_IDS:
                self.get_logger().info(f'Ignoring marker {tag_id} (known false detection)')
                continue
                
            try:
                # Look up transform from base to AR tag
                transform = self.tf_buffer.lookup_transform(
                    'base',  
                    f'ar_marker_{tag_id}',  
                    rclpy.time.Time(),  
                    timeout=rclpy.duration.Duration(seconds=0.1)
                )
                
                # Calculate distances
                trans = transform.transform.translation
                distance_3d = math.sqrt(trans.x**2 + trans.y**2 + trans.z**2)
                horizontal_distance = math.sqrt(trans.x**2 + trans.y**2)
                
                # Filter out markers that are clearly out of reach
                if horizontal_distance > MAX_HORIZONTAL_REACH:
                    self.get_logger().info(
                        f'Ignoring marker {tag_id} - too far: {horizontal_distance*1000:.0f}mm (max: {MAX_HORIZONTAL_REACH*1000:.0f}mm)'
                    )
                    continue
                
                if distance_3d < min_distance:
                    min_distance = distance_3d
                    nearest_tag = {
                        'id': tag_id,
                        'transform': transform,
                        'distance': distance_3d
                    }
                    
            except Exception as e:
                self.get_logger().warn(f'Could not get transform for tag {tag_id}: {e}')
                continue
        
        if nearest_tag:
            self.get_logger().info(
                f'Nearest AR tag: ID {nearest_tag["id"]} at {nearest_tag["distance"]*1000:.0f}mm'
            )
        
        return nearest_tag
    
    def calculate_pick_position_above_tag(self, tag_transform, tag_id=None):
        """
        Calculate flange position directly above AR tag for picking.
        Flange (gripper) is aligned horizontally with the AR marker.
        Returns None if out of reach.
        """
        trans = tag_transform.transform.translation
        
        # Position flange directly above the AR tag (no camera offset - flange aligned with tag)
        # Height above table: varies by tag ID (e.g. lower height for AR tag 10)
        if tag_id == 10:
            pick_height = 0.33 
        else:
            pick_height = 0.33  
        
        target_x = trans.x  
        target_y = (trans.y) + 0.02  
        target_z = pick_height  
        
        self.get_logger().info(
            f'AR tag detected at: X={trans.x:.3f}m, Y={trans.y:.3f}m, Z={trans.z:.3f}m'
        )
        self.get_logger().info(
            f'Flange target: X={target_x:.3f}m, Y={target_y:.3f}m, Z={target_z:.3f}m (directly above AR tag)'
        )
        
        # Check if position is within reach
        # TM5-700 has 700mm reach, using 650mm for safety margin
        distance_from_base = math.sqrt(target_x**2 + target_y**2)
        max_safe_reach = 0.70  
        
        if distance_from_base > max_safe_reach:
            self.get_logger().warn(
                f'Target at {distance_from_base*1000:.0f}mm from base '
                f'(max safe reach: {max_safe_reach*1000:.0f}mm) - attempting anyway'
            )
        
        # Below table/base
        if target_z < 0.0:  
            self.get_logger().error(f'OUT OF REACH: Flange Z position is negative: {target_z:.3f}m')
            return None
        
        # Too high
        if target_z > 0.9: 
            self.get_logger().error(f'OUT OF REACH: Flange Z position too high: {target_z:.3f}m')
            return None
        
        self.get_logger().info(
            f'Flange target: ({target_x:.3f}, {target_y:.3f}, {target_z:.3f})m - directly above AR tag'
        )
        self.get_logger().info(
            f'  Horizontal distance from base: {distance_from_base*1000:.0f}mm'
        )

        # Publish target pose for visualization
        pose = PointStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = "base"  
        pose.point.x = float(target_x)
        pose.point.y = float(target_y)
        pose.point.z = float(target_z)
        self.tag_position_pub.publish(pose)

        self.get_logger().info(f"Published flange target position: ({target_x:.3f}, {target_y:.3f}, {target_z:.3f})m")
        
        # Use vertical flange orientation (gripper pointing down)
        # Roll=180° keeps flange vertical
        result = {
            'x': target_x,
            'y': target_y,
            'z': target_z,
            'roll': 3.14159, 
            'pitch': 0.0,
            'yaw': 0.0
        }
        
        # Publish a TF frame for the pick target so we can visualize it in RViz
        self._publish_target_tf('pick_target', result)
        
        return result
    
    def calculate_placement_position(self, tag_transform, target_placement_tag=5):
        """
        Calculate flange position for placement:
        - 2 feet (0.6096m) away from AR tag along its Z axis (blue axis)
        - End effector perpendicular to ground (gripper pointing horizontally toward tag)
        - Different offsets for AR tag 5 vs AR tag 0 drop-off locations
        
        Returns None if out of reach.
        """
        trans = tag_transform.transform.translation
        rot = tag_transform.transform.rotation
        
        # Distance from AR tag: 2 feet = 0.6096m
        placement_distance = 0.6096  
        
        # Get AR tag position in base frame
        tag_x = trans.x
        tag_y = trans.y
        tag_z = trans.z
        
        # Get tag orientation (quaternion)
        qx = rot.x
        qy = rot.y
        qz = rot.z
        qw = rot.w
        
        # Extract AR tag's Z axis (blue axis) from quaternion (direction tag is facing)
        tag_z_axis_x = 2 * (qx * qz + qw * qy)
        tag_z_axis_y = 2 * (qy * qz - qw * qx)
        tag_z_axis_z = 1 - 2 * (qx * qx + qy * qy)
        
        self.get_logger().info(
            f'Placement AR tag {target_placement_tag} at: X={tag_x:.3f}m, Y={tag_y:.3f}m, Z={tag_z:.3f}m'
        )
        self.get_logger().info(
            f'AR tag Z axis (blue): ({tag_z_axis_x:.3f}, {tag_z_axis_y:.3f}, {tag_z_axis_z:.3f})'
        )
        
        # Different offsets for different drop-off locations
        if target_placement_tag == 5:
            # AR tag 5 drop-off offsets (for picked tags 2, 3)
            offset_x = 0.10
            offset_y = -0.1
            offset_z = 0.18
            self.get_logger().info(f'Using AR tag 5 offsets: X+{offset_x}, Y{offset_y}, Z+{offset_z}')
        else:  
            # AR tag 0 drop-off offsets (for picked tags 6, 8, 10)
            offset_x = 0.1
            offset_y = -0.1
            offset_z = 0.07
            self.get_logger().info(f'Using AR tag 0 offsets: X+{offset_x}, Y{offset_y}, Z+{offset_z}')
        
        # Position flange 2 feet along AR tag's Z axis (blue axis)
        target_x = tag_x + placement_distance * tag_z_axis_x + offset_x
        target_y = tag_y + placement_distance * tag_z_axis_y + offset_y
        target_z = (tag_z + placement_distance * tag_z_axis_z) + offset_z
        
        self.get_logger().info(
            f'Placement target: X={target_x:.3f}m, Y={target_y:.3f}m, Z={target_z:.3f}m (2ft along tag Z axis)'
        )
        
        # Check if position is within reach
        distance_from_base = math.sqrt(target_x**2 + target_y**2)
        max_safe_reach = 0.65
        
        if distance_from_base > max_safe_reach:
            self.get_logger().warn(
                f'Placement at {distance_from_base*1000:.0f}mm from base - attempting anyway'
            )
        
        if target_z < 0.05:  # Too low
            self.get_logger().warn(f'Target Z too low ({target_z:.3f}m), clamping to 0.15m')
            target_z = 0.15
        
        if target_z > 0.8:  # Too high for TM5-700
            self.get_logger().warn(f'Target Z too high ({target_z:.3f}m), clamping to 0.6m')
            target_z = 0.6
        
        # Calculate yaw angle: direction from PLACEMENT to TAG
        # Makes gripper face toward the tag
        dx = tag_x - target_x
        dy = tag_y - target_y
        yaw_to_face_tag = math.atan2(dy, dx)
        
        self.get_logger().info(
            f'Placement position: ({target_x:.3f}, {target_y:.3f}, {target_z:.3f})m'
        )
        self.get_logger().info(
            f'  Yaw angle: {yaw_to_face_tag * 180 / 3.14159:.1f}° (facing toward tag from base)'
        )
        
        # End effector perpendicular to ground (gripper pointing horizontally)
        result = {
            'x': target_x,
            'y': target_y,
            'z': target_z + 0.05 if target_placement_tag == 5 else target_z,
            'roll': 1.5708,   
            'pitch': 0.0,     
            'yaw': yaw_to_face_tag + 1.5708 
        }
        
        # Publish a TF frame for the placement target so we can visualize it in RViz
        self._publish_target_tf('placement_target', result)
        
        return result
    
    def execute_mini_test_sequence(self):
        """Mini test: Move to test pose, find AR tag 5, move to placement position"""
        if self.executing_pick_sequence:
            self.get_logger().warn('Sequence already running')
            return
        
        self.stop_requested = False  # Clear any previous stop request
        self.executing_pick_sequence = True
        threading.Thread(target=self._mini_test_sequence_thread, daemon=True).start()
    
    def _mini_test_sequence_thread(self):
        """Background thread for mini test sequence; scan and pick up object only"""
        try:
            # Move to scanning position
            self.get_logger().info('MINI TEST: Moving to scanning position...')
            scan_position = [1.689, -0.590, 1.641, 0.161, 1.480, 0.00]
            # Open gripper
            self._send_gripper_command(0)  
            
            if self._check_stop_requested(): return
            
            if not self._move_to_joint_position(scan_position, timeout_sec=10.0):
                self.get_logger().error('Failed to reach scan position')
                self.executing_pick_sequence = False
                return
            
            if self._check_stop_requested(): return
            self.get_logger().info('Reached scanning position')
            
            # Enable AR tag detection and scan until valid tag found
            self.get_logger().info('Enabling AR tag detection...')
            self.enable_ar_tag_detection(True)
            
            self.detected_ar_tags = []
            self.get_logger().info('Scanning for AR tags (will pick up as soon as valid tag found)...')
            
            # Scan until we find a valid tag (30 second timeout for safety)
            scan_start = time.time()
            max_scan_time = 30.0
            nearest_tag = None
            
            while (time.time() - scan_start) < max_scan_time:
                if self._check_stop_requested(): return
                
                # Try to find a valid nearby tag
                nearest_tag = self.find_nearest_ar_tag()
                if nearest_tag:
                    self.get_logger().info(f'🎯 Found valid tag {nearest_tag["id"]} at distance {nearest_tag["distance"]:.3f}m - proceeding to pick!')
                    break
                
                # Log detected markers periodically
                if len(self.detected_ar_tags) > 0:
                    elapsed = time.time() - scan_start
                    if int(elapsed) % 2 == 0: 
                        self.get_logger().info(f'  👀 Detected markers: {self.detected_ar_tags} (searching for valid one...)')
                
                time.sleep(0.1)
            
            if not nearest_tag:
                self.get_logger().error('No valid AR tags found after 30 seconds! Aborting.')
                self.executing_pick_sequence = False
                return
            
            if self._check_stop_requested(): return
            
            # Calculate pick position
            self.get_logger().info('Calculating pick position...')
            pick_pose = self.calculate_pick_position_above_tag(nearest_tag['transform'], nearest_tag['id'])
            
            if pick_pose is None:
                self.get_logger().error('Target out of reach!')
                self.executing_pick_sequence = False
                return
            
            self.get_logger().info(
                f'Pick position: X={pick_pose["x"]:.3f}m, Y={pick_pose["y"]:.3f}m, Z={pick_pose["z"]:.3f}m'
            )
            
            #Compute IK and move to pick position
            self.get_logger().info('Computing IK...')
            joint_angles = self._compute_ik_sync(
                pick_pose['x'], pick_pose['y'], pick_pose['z'],
                pick_pose['roll'], pick_pose['pitch'], pick_pose['yaw'],
                timeout=5.0
            )
            
            if joint_angles is None:
                self.get_logger().error('IK failed - unreachable')
                self.executing_pick_sequence = False
                return
            
            if self._check_stop_requested(): return
            
            self.get_logger().info(f'Moving to pick position...')
            self.get_logger().info(f'   Joints: {[f"{j*180/3.14159:.1f}°" for j in joint_angles]}')
            
            if self._move_to_joint_position(joint_angles, timeout_sec=15.0):
                self.get_logger().info('Reached pick position!')
                
                # Close gripper to grasp object
                gripper_values = {0: 86, 1: 125, 2: 125, 3: 134, 4: 153}
                tag_id = nearest_tag['id']
                gripper_close_value = gripper_values.get(tag_id, 125)
                
                self.get_logger().info(f'Closing gripper (tag {tag_id}; value {gripper_close_value})...')
                self._send_gripper_command(gripper_close_value)
                time.sleep(1.0)
                
                self.get_logger().info('Object grasped!')
                self.get_logger().info('MINI TEST COMPLETE - Object picked up!')
            else:
                self.get_logger().error('Failed to reach pick position')
                
        except Exception as e:
            self.get_logger().error(f'Mini test failed: {e}')
        finally:
            self.executing_pick_sequence = False
    
    # Waypoint sequences
    def execute_waypoint_batch1(self):
        """Execute Batch 1 waypoint sequence (A B C D E F)"""
        if self.executing_pick_sequence:
            self.get_logger().warn('Sequence already running')
            return
        
        self.stop_requested = False
        self.executing_pick_sequence = True
        threading.Thread(target=self._waypoint_batch1_thread, daemon=True).start()
    
    def _waypoint_batch1_thread(self):
        """Background thread for Batch 1 waypoint sequence"""
        try:
            self.get_logger().info('FRIDGE: Starting waypoint sequence A K')
            
            # Waypoints: [J1, J2, J3, J4, J5, J6] in degrees, gripper value
            # gripper_before=True means set gripper before moving (maintain grip while moving)
            # gripper_before=False means set gripper after moving (grab/release at position)
            # velocity/acc_time: per-waypoint overrides (default is Option 2: 1.2, 0.3)
            # C, D, E, F use original slow speed (0.15, 0.5)
            # H uses in-between speed (0.675, 0.4)
            waypoints = [
                {'name': 'A', 'joints': [129.7, -98.0, 134.7, -38.1, -42.9, 0.0], 'gripper': 0, 'gripper_before': True},
                {'name': 'B', 'joints': [151.0, -103.6, 97.4, 1.7, -56.4, 0.0], 'gripper': 153, 'gripper_before': False, 'velocity': 0.675, 'acc_time': 0.4},
                {'name': 'C', 'joints': [151.0, -103.6, 97.4, 1.7, -56.4, 0.0], 'gripper': 255, 'gripper_before': False, 'velocity': 0.15, 'acc_time': 0.5},
                {'name': 'D', 'joints': [150.4, -104.9, 117.5, -14.0, -80.9, 0.0], 'gripper': 255, 'gripper_before': True, 'velocity': 0.15, 'acc_time': 0.5},
                {'name': 'E', 'joints': [150.4, -104.9, 122.0, -16.6, -80.9, 0.0], 'gripper': 160, 'gripper_before': True, 'velocity': 0.15, 'acc_time': 0.5},
                {'name': 'F', 'joints': [150.7, -104.9, 124.1, -18.6, -100.5, 0.0], 'gripper': 160, 'gripper_before': True, 'velocity': 0.15, 'acc_time': 0.5},
                {'name': 'G', 'joints': [150.7, -104.9, 124.1, -18.6, -100.5, 0.0], 'gripper': 0, 'gripper_before': True},
                {'name': 'H', 'joints': [150.7, -104.9, 124.1, -23.2, -158.3, 0.0], 'gripper': 0, 'gripper_before': True, 'velocity': 1.2, 'acc_time': 0.3},
                {'name': 'I', 'joints': [133.6, 16.6, -48.0, 35.5, -95.0, 0.0], 'gripper': 255, 'gripper_before': False, 'velocity': 1.2, 'acc_time': 0.3},
                {'name': 'J', 'joints': [136.1, -37.0, -12.7, 50.1, -91.8, 0.0], 'gripper': 255, 'gripper_before': True, 'velocity': 0.675, 'acc_time': 0.4},
                {'name': 'K', 'joints': [206.6, 36.9, -56.5, -22.1, -177.7, 0.0], 'gripper': 255, 'gripper_before': True},
            ]
            
            # Motion Profile Option 2 (Moderate): velocity 1.2 rad/s, acc_time 0.3s
            default_velocity = 1.2
            acc_time_sec = 0.3
            
            for wp in waypoints:
                if self._check_stop_requested():
                    return
                
                # Set gripper BEFORE move if specified (e.g., open gripper before approaching)
                if wp.get('gripper_before', False):
                    self.get_logger().info(f'Setting gripper to {wp["gripper"]} BEFORE move')
                    self._send_gripper_command(wp['gripper'])
                    # Wait for gripper to finish
                    time.sleep(0.8)  
                
                # Use per-waypoint velocity/acc_time or default
                wp_velocity = wp.get('velocity', default_velocity)
                wp_acc_time = wp.get('acc_time', acc_time_sec)
                self.get_logger().info(f'Moving to waypoint {wp["name"]}... (vel={wp_velocity} rad/s, acc={wp_acc_time}s)')
                
                # Convert degrees to radians
                positions_rad = [math.radians(d) for d in wp['joints']]
                
                # Move to position using direct command
                if not self._send_joint_position_direct(positions_rad, velocity=wp_velocity, acc_time=wp_acc_time):
                    self.get_logger().error(f'Failed to send command for waypoint {wp["name"]}')
                    return
                
                # Wait for motion to complete
                if not self._wait_for_motion_complete(timeout_sec=60.0):
                    self.get_logger().error(f'Timeout reaching waypoint {wp["name"]}')
                    return
                
                # Set gripper AFTER move if specified (e.g., close gripper to grab)
                if not wp.get('gripper_before', False):
                    self.get_logger().info(f'Setting gripper to {wp["gripper"]} AFTER move')
                    self._send_gripper_command(wp['gripper'])
                    # Wait for gripper to finish
                    time.sleep(0.8)  
                
                self.get_logger().info(f'Waypoint {wp["name"]} complete')
            
            self.get_logger().info('FRIDGE SEQUENCE COMPLETE!')
            
        except Exception as e:
            self.get_logger().error(f'Fridge sequence failed: {e}')
        finally:
            self.executing_pick_sequence = False
    
    def execute_waypoint_batch2(self):
        """Execute Batch 2 waypoint sequence (placeholder)"""
        if self.executing_pick_sequence:
            self.get_logger().warn('Sequence already running')
            return
        
        self.stop_requested = False
        self.executing_pick_sequence = True
        threading.Thread(target=self._waypoint_batch2_thread, daemon=True).start()
    
    def _waypoint_batch2_thread(self):
        """Background thread for Batch 2 waypoint sequence - placeholder"""
        try:
            self.get_logger().info('BATCH 2: Not configured yet - send me the waypoints!')
        except Exception as e:
            self.get_logger().error(f'Batch 2 sequence failed: {e}')
        finally:
            self.executing_pick_sequence = False
    
    def stop_sequence(self):
        """Stop the currently running sequence and halt robot motion"""
        if not self.executing_pick_sequence:
            self.get_logger().info('No sequence running to stop')
            return
        
        self.get_logger().warn('STOP REQUESTED. Aborting sequence...')
        self.stop_requested = True
        
        # Send STOP command to robot via SetEvent service
        try:
            if self.set_event_client.wait_for_service(timeout_sec=1.0):
                req = SetEvent.Request()
                req.func = SetEvent.Request.STOP 
                req.arg0 = 0
                req.arg1 = 0
                future = self.set_event_client.call_async(req)
                # Don't wait for result - just fire and forget for immediate stop
                self.get_logger().info('STOP command sent to robot')
            else:
                self.get_logger().warn('SetEvent service not available - robot may continue moving')
        except Exception as e:
            self.get_logger().error(f'Error sending stop command: {e}')
    
    def _check_stop_requested(self):
        """Check if stop was requested and handle cleanup. Returns True if should abort."""
        if self.stop_requested:
            self.get_logger().warn('Sequence aborted by user')
            self.executing_pick_sequence = False
            self.stop_requested = False  
            return True
        return False
    
    def execute_pick_sequence(self):
        """Execute the full pick sequence: scan position -> detect -> move to pick"""
        if self.executing_pick_sequence:
            self.get_logger().warn('Pick sequence already running')
            return
        
        # Clear any previous stop request
        self.stop_requested = False  
        self.executing_pick_sequence = True
        self.sequence_step = 0
        
        # Start sequence in separate thread to avoid blocking
        threading.Thread(target=self._pick_sequence_thread, daemon=True).start()
    
    def _pick_sequence_thread(self):
        """Background thread for pick sequence execution"""
        try:
            # Move to scanning position (uses same mechanism as "Go to Zero" button)
            self.get_logger().info('Step 1: Moving to scanning position...')
            # Scanning position: J1=96.8°, J2=-33.8°, J3=94.0°, J4=9.2°, J5=84.8°, J6=0.0°
            scan_position = [1.689, -0.590, 1.641, 0.161, 1.480, 0.00]
            # Close to 0 out of 255
            self._send_gripper_command(0)  
            
            if self._check_stop_requested(): return
            
            if not self._move_to_joint_position(scan_position, timeout_sec=10.0):
                self.get_logger().error('Failed to reach scan position')
                self.executing_pick_sequence = False
                return
            
            if self._check_stop_requested(): return
            self.get_logger().info('Reached scanning position')
            
            # Enable AR tag detection and scan until valid tag found
            self.get_logger().info('Step 2: Enabling AR tag detection...')
            self.enable_ar_tag_detection(True)
            
            self.detected_ar_tags = []
            self.get_logger().info('Scanning for AR tags (will pick up as soon as valid tag found)...')
            
            # Scan until we find a valid tag (with 30 second timeout for safety)
            scan_start = time.time()
            max_scan_time = 30.0
            nearest_tag = None
            
            while (time.time() - scan_start) < max_scan_time:
                if self._check_stop_requested(): return
                
                # Try to find a valid nearby tag
                nearest_tag = self.find_nearest_ar_tag()
                if nearest_tag:
                    self.get_logger().info(f'🎯 Found valid tag {nearest_tag["id"]} at distance {nearest_tag["distance"]:.3f}m - proceeding to pick!')
                    break
                
                # Log detected markers periodically
                if len(self.detected_ar_tags) > 0:
                    elapsed = time.time() - scan_start
                    # Log every 2 seconds
                    if int(elapsed) % 2 == 0:  
                        self.get_logger().info(f'  👀 Detected markers: {self.detected_ar_tags} (searching for valid one...)')
                
                time.sleep(0.1)
            
            if not nearest_tag:
                self.get_logger().error('No valid AR tags found after 30 seconds! Aborting.')
                self.get_logger().info('Returning to home position...')
                self._move_to_joint_position([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], timeout_sec=10.0)
                self.executing_pick_sequence = False
                return
            
            if self._check_stop_requested(): return
            
            # Calculate pick position and get IK solution
            self.get_logger().info('Step 4: Calculating pick position...')
            pick_pose = self.calculate_pick_position_above_tag(nearest_tag['transform'], nearest_tag['id'])
            
            if pick_pose is None:
                # Target is out of reach - return to home position
                self.get_logger().error('Target out of reach! Returning to home position...')
                self._move_to_joint_position([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], timeout_sec=10.0)
                self.executing_pick_sequence = False
                return
            
            self.get_logger().info(
                f'Pick position calculated: '
                f'X={pick_pose["x"]:.3f}m, Y={pick_pose["y"]:.3f}m, Z={pick_pose["z"]:.3f}m'
            )
            
            # Compute IK and move to pick position using PTP_J
            self.get_logger().info('Step 5: Computing IK for pick position...')
            
            # Use MoveIt IK to compute joint angles for the Cartesian target
            joint_angles = self._compute_ik_sync(
                pick_pose['x'],
                pick_pose['y'],
                pick_pose['z'],
                pick_pose['roll'],
                pick_pose['pitch'],
                pick_pose['yaw'],
                timeout=5.0
            )
            
            if joint_angles is None:
                self.get_logger().error('IK failed - target pose is unreachable')
                self.get_logger().info('Returning to home position...')
                self._move_to_joint_position([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], timeout_sec=10.0)
                self.executing_pick_sequence = False
                return
            
            if self._check_stop_requested(): return
            
            # Move to pick position (same mechanism as "Go to Zero" button)
            self.get_logger().info(f'Moving to pick position...')
            self.get_logger().info(f'   Joint angles: {[f"{j*180/3.14159:.1f}°" for j in joint_angles]}')
            
            if self._move_to_joint_position(joint_angles, timeout_sec=15.0):
                self.get_logger().info('Reached pick position!')
                
                # Step 6: Close gripper to grasp object
                # Different gripper values for different AR tags
                gripper_values = {
                    0: 86,    # AR tag 0
                    1: 125,   # AR tag 1 
                    2: 125,   # AR tag 2 
                    3: 134,   # AR tag 3
                    4: 153,   # AR tag 4
                }
                tag_id = nearest_tag['id']
                gripper_close_value = gripper_values.get(tag_id, 125)  
                
                self.get_logger().info(f'Step 6: Closing gripper to grasp (tag {tag_id}; value {gripper_close_value})...')
                self._send_gripper_command(gripper_close_value)
                # Wait for gripper to close
                time.sleep(1.0)  
                
                self.get_logger().info('Object grasped!')
                
                if self._check_stop_requested(): return
                
                # Determine drop-off location based on picked tag ID
                # Tags 6, 8, 10 --> drop at AR tag 0
                # Tags 7, 9, 11 --> drop at AR tag 5
                if tag_id in [4, 6, 8, 10]:
                    target_placement_tag = 0
                    scan_position = [
                        29.2 * 3.14159 / 180,   
                        6.9 * 3.14159 / 180,    
                        147.3 * 3.14159 / 180,  
                        -136.9 * 3.14159 / 180, 
                        13.2 * 3.14159 / 180,   
                        16.6 * 3.14159 / 180    
                    ]
                    self.get_logger().info(f'Picked tag {tag_id}. Dropping at AR tag 0')
                elif tag_id in [7, 9, 11]:
                    target_placement_tag = 5
                    scan_position = [-0.33, -0.77, 1.42, -0.52, 1.62, 0.0]  
                    self.get_logger().info(f'Picked tag {tag_id}. Dropping at AR tag 5')
                else:
                    # Default: drop at AR tag 5 for any other tags
                    target_placement_tag = 5
                    scan_position = [-0.33, -0.77, 1.42, -0.52, 1.62, 0.0]  # radians
                    self.get_logger().info(f'Picked tag {tag_id}. Dropping at AR tag 5 (default)')
                
                # Step 7: Move to scanning/holding position
                self.get_logger().info(f'Step 7: Moving to scan position for AR tag {target_placement_tag}...')
                
                if not self._move_to_joint_position(scan_position, timeout_sec=10.0):
                    self.get_logger().error('Failed to reach scan position')
                    self.executing_pick_sequence = False
                    return
                
                self.get_logger().info('Reached scan position')
                
                if self._check_stop_requested(): return
                
                # Scan for specific placement AR tag (5 second timeout)
                self.get_logger().info(f'Step 8: Scanning for AR tag {target_placement_tag} (5 second timeout)...')
                self.detected_ar_tags = []
                placement_tag = None
                
                # 5 seconds to find the placement tag
                scan_timeout = 5.0  
                scan_start = time.time()
                
                while (time.time() - scan_start) < scan_timeout:
                    if self._check_stop_requested(): return
                    # Check for the specific target placement tag
                    for marker_id in self.detected_ar_tags:
                        # Only look for the target tag
                        if marker_id != target_placement_tag:  
                            continue
                        
                        # Try to get transform for this marker
                        try:
                            transform = self.tf_buffer.lookup_transform(
                                'base',
                                f'ar_marker_{marker_id}',
                                rclpy.time.Time(),
                                timeout=rclpy.duration.Duration(seconds=0.1)
                            )
                            
                            trans = transform.transform.translation
                            distance = math.sqrt(trans.x**2 + trans.y**2 + trans.z**2)
                            
                            self.get_logger().info(
                                f'  Found placement marker ID {marker_id} at {distance*1000:.0f}mm'
                            )
                            
                            placement_tag = {
                                'id': marker_id,
                                'transform': transform,
                                'distance': distance
                            }
                            break 
                            
                        except Exception as e:
                            continue  
                    
                    if placement_tag:
                        break  
                    
                    time.sleep(0.2)
                    remaining = scan_timeout - (time.time() - scan_start)
                    if remaining > 0 and int(remaining) != int(remaining + 0.2):
                        self.get_logger().info(f'  Still scanning for AR tag {target_placement_tag}... ({remaining:.1f}s remaining)')
                
                if not placement_tag:
                    self.get_logger().error(f'AR tag {target_placement_tag} not found after 5 seconds!')
                    self.get_logger().info('Returning to home position...')
                    self._move_to_joint_position([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], timeout_sec=10.0)
                    self.executing_pick_sequence = False
                    return
                
                self.get_logger().info(f'Found placement tag: ID {placement_tag["id"]}')
                
                # Calculate placement position (2 feet away from tag, along Z axis)
                self.get_logger().info(f'Step 10: Calculating placement position for AR tag {target_placement_tag}...')
                place_pose = self.calculate_placement_position(placement_tag['transform'], target_placement_tag)
                
                if place_pose is None:
                    self.get_logger().error('Placement position out of reach')
                    self._move_to_joint_position([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], timeout_sec=10.0)
                    self.executing_pick_sequence = False
                    return
                
                self.get_logger().info(
                    f'Placement position: X={place_pose["x"]:.3f}m, Y={place_pose["y"]:.3f}m, Z={place_pose["z"]:.3f}m'
                )
                
                # Compute IK for APPROACH position (different offsets per drop-off location)
                approach_pose = place_pose.copy()
                
                if target_placement_tag == 5:
                    # AR tag 5 approach offsets (relative to placement position)
                    approach_pose['x'] = place_pose['x'] - 0.16  
                    approach_pose['y'] = place_pose['y'] + 0.1  
                    approach_pose['z'] = place_pose['z']  + 0.05 
                    self.get_logger().info('Using AR tag 5 approach offsets')
                else:  
                    # AR tag 0 approach offsets (relative to placement position)
                    approach_pose['x'] = place_pose['x'] - 0.16 
                    approach_pose['y'] = place_pose['y'] + 0.1 
                    approach_pose['z'] = place_pose['z']  
                    self.get_logger().info('Using AR tag 0 approach offsets')
                
                self.get_logger().info('Step 11a: Computing IK for approach position...')
                self.get_logger().info(f'   Approach: ({approach_pose["x"]:.3f}, {approach_pose["y"]:.3f}, {approach_pose["z"]:.3f})m')
                self.get_logger().info(f'   Final:    ({place_pose["x"]:.3f}, {place_pose["y"]:.3f}, {place_pose["z"]:.3f})m')
                
                approach_joint_angles = self._compute_ik_sync(
                    approach_pose['x'],
                    approach_pose['y'],
                    approach_pose['z'],
                    approach_pose['roll'],
                    approach_pose['pitch'],
                    approach_pose['yaw'],
                    timeout=5.0
                )
                
                if approach_joint_angles is None:
                    self.get_logger().error('IK failed for approach position')
                    self._move_to_joint_position([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], timeout_sec=10.0)
                    self.executing_pick_sequence = False
                    return
                
                if self._check_stop_requested(): return
                
                # Move to APPROACH position first
                self.get_logger().info('Step 12a: Moving to approach position...')
                self.get_logger().info(f'   Joint angles: {[f"{j*180/3.14159:.1f}°" for j in approach_joint_angles]}')
                
                if not self._move_to_joint_position(approach_joint_angles, timeout_sec=15.0):
                    self.get_logger().error('Failed to reach approach position')
                    self._move_to_joint_position([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], timeout_sec=10.0)
                    self.executing_pick_sequence = False
                    return
                
                self.get_logger().info('Reached approach position')
                
                if self._check_stop_requested(): return
                
                # Compute IK for FINAL placement position
                self.get_logger().info('Step 11b: Computing IK for final placement...')
                
                if target_placement_tag == 0:
                    # Hardcoded final placement position for AR tag 0 drop-off
                    place_joint_angles = [
                        -0.17,  
                        0.57,   
                        1.80,   
                        -2.32,  
                        1.00,   
                        0.08    
                    ]
                    self.get_logger().info('Using hardcoded joint values for AR tag 0 final placement')
                else:
                    # AR tag 5: Use IK-based calculation
                    # Extra Z offset for AR tag 5 final position
                    final_z = place_pose['z'] + 0.08
                    
                    place_joint_angles = self._compute_ik_sync(
                        place_pose['x'],
                        place_pose['y'],
                        final_z,  
                        place_pose['roll'],
                        place_pose['pitch'],
                        place_pose['yaw'],
                        timeout=5.0
                    )
                    
                    if place_joint_angles is None:
                        self.get_logger().error('IK failed for final placement position')
                        self._move_to_joint_position([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], timeout_sec=10.0)
                        self.executing_pick_sequence = False
                        return
                
                if self._check_stop_requested(): return
                
                # Move to FINAL placement position
                self.get_logger().info('Step 12b: Moving to final placement position...')
                self.get_logger().info(f'   Joint angles: {[f"{j*180/3.14159:.1f}°" for j in place_joint_angles]}')
                
                if self._move_to_joint_position(place_joint_angles, timeout_sec=15.0):
                    self.get_logger().info('Reached final placement position!')
                    
                    # Open gripper to release object
                    self.get_logger().info('Opening gripper to release...')
                    self._send_gripper_command(0)  
                    # Wait for gripper to open
                    time.sleep(0.5)  
                    
                    # Move to retract position
                    if target_placement_tag == 5:
                        self.get_logger().info('Step 13: Moving to retract position (AR tag 5)...')
                        retract_position = [
                            30.9 * 3.14159 / 180,   
                            -50.4 * 3.14159 / 180,  
                            97.4 * 3.14159 / 180,   
                            -44.7 * 3.14159 / 180,  
                            64.7 * 3.14159 / 180,   
                            -6.3 * 3.14159 / 180    
                        ]
                        if self._move_to_joint_position(retract_position, timeout_sec=10.0):
                            self.get_logger().info('Reached retract position')
                        else:
                            self.get_logger().warn('Failed to reach retract position')
                    elif target_placement_tag == 0:
                        self.get_logger().info('Step 13: Moving to retract position (AR tag 0)...')
                        retract_position = [
                            74.5 * 3.14159 / 180,   
                            -15.5 * 3.14159 / 180,  
                            146.7 * 3.14159 / 180,  
                            -132.9 * 3.14159 / 180, 
                            17.2 * 3.14159 / 180,   
                            0.0                      
                        ]
                        if self._move_to_joint_position(retract_position, timeout_sec=10.0):
                            self.get_logger().info('Reached retract position')
                        else:
                            self.get_logger().warn('Failed to reach retract position')
                    
                    self.get_logger().info('Pick and place sequence complete!')
                else:
                    self.get_logger().error('Failed to reach final placement position')
                
            else:
                self.get_logger().error('Failed to reach pick position')
                # Return to home on failure
                self.get_logger().info('Returning to home position...')
                self._move_to_joint_position([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], timeout_sec=10.0)
            
        except Exception as e:
            self.get_logger().error(f'Pick sequence failed: {e}')
            import traceback
            self.get_logger().error(traceback.format_exc())
        finally:
            self.executing_pick_sequence = False
    
    def shutdown(self):
        """Clean shutdown (safe to call multiple times)"""
        if not self.running:
            return  
        
        self.running = False
        
        # Disable AR tag detection on shutdown
        try:
            if self.ar_tag_enabled:
                self.enable_ar_tag_detection(False)
        except Exception as e:
            print(f"AR tag shutdown error: {e}")
        
        try:
            if self.gripper_client:
                self.gripper_client.close()
                self.gripper_client = None
        except Exception as e:
            print(f"Gripper shutdown error: {e}")


def create_gui(robot_node):
    """Create tkinter GUI with robot control and 4-camera recording"""
    root = tk.Tk()
    root.title("TM5-700 Robot Controller")
    root.geometry("1400x800")
    
    style = ttk.Style()
    style.theme_use('clam')
    
    # Main container with two columns: controls (left) & camera (right)
    main_container = ttk.Frame(root, padding="10")
    main_container.grid(row=0, column=0, sticky=(tk.W, tk.E, tk.N, tk.S))
    
    # Left column: Robot controls  
    control_frame = ttk.Frame(main_container)
    control_frame.grid(row=0, column=0, sticky=(tk.W, tk.E, tk.N, tk.S), padx=(0, 10))
    
    # Right column: Camera view
    camera_frame = ttk.Frame(main_container, relief='sunken', borderwidth=2)
    camera_frame.grid(row=0, column=1, sticky=(tk.W, tk.E, tk.N, tk.S))
    
    # Widget initialization flag
    widgets_initialized = {'ready': False}
    sliders_synced = {'done': False}  
    
    # Robot controls
    title = ttk.Label(control_frame, text="Robot Control", 
                     font=('Arial', 14, 'bold'))
    title.grid(row=0, column=0, columnspan=3, pady=10)
    
    # Robot service status indicator
    robot_service_status = ttk.Label(control_frame, text="Checking robot service...", 
                                     font=('Arial', 9), foreground='orange')
    robot_service_status.grid(row=1, column=0, columnspan=3, pady=(0, 10))
    
    sliders = []
    value_labels = []
    info_labels = []
    
    joint_display_names = [
        "Joint 1 (Shoulder 1)",
        "Joint 2 (Shoulder 2)",
        "Joint 3 (Elbow)",
        "Joint 4 (Wrist 1)",
        "Joint 5 (Wrist 2)",
        "Joint 6 (Wrist 3)",
    ]
    
    for i, (joint_name, display_name) in enumerate(zip(robot_node.joint_names, joint_display_names)):
        slider_row = (i * 2) + 2  
        info_row = slider_row + 1
        
        label = ttk.Label(control_frame, text=display_name, font=('Arial', 10, 'bold'))
        label.grid(row=slider_row, column=0, sticky=tk.W, pady=(10, 2))
        
        limits = robot_node.joint_limits[joint_name]
        slider = tk.Scale(
            control_frame,
            from_=limits[0],
            to=limits[1],
            resolution=0.01,
            orient=tk.HORIZONTAL,
            length=300,
            command=lambda val, idx=i: robot_node.set_joint_target(idx, float(val))
        )
        slider.set(0.0)
        slider.grid(row=slider_row, column=1, padx=5, pady=(10, 2))
        sliders.append(slider)
        
        val_label = ttk.Label(control_frame, text="0.0°", font=('Arial', 9, 'bold'))
        val_label.grid(row=slider_row, column=2, sticky=tk.W, pady=(10, 2))
        value_labels.append(val_label)
        
        info_label = ttk.Label(
            control_frame, 
            text="Pos: 0.0° | Vel: 0.00 rad/s | Effort: 0.0 Nm",
            font=('Courier', 8),
            foreground='blue'
        )
        info_label.grid(row=info_row, column=0, columnspan=3, sticky=tk.W, padx=10, pady=(0, 5))
        info_labels.append(info_label)
    
    # Gripper slider
    row = (len(robot_node.joint_names) * 2) + 1
    gripper_label = ttk.Label(control_frame, text="Gripper (0=Open, 255=Closed)", 
                              font=('Arial', 10, 'bold'))
    gripper_label.grid(row=row, column=0, sticky=tk.W, pady=15)
    
    gripper_slider = tk.Scale(
        control_frame,
        from_=0,
        to=255,
        resolution=1,
        orient=tk.HORIZONTAL,
        length=300,
        command=lambda val: robot_node.set_gripper_target(float(val))
    )
    gripper_slider.set(0)
    gripper_slider.grid(row=row, column=1, padx=5, pady=15)
    
    gripper_val_label = ttk.Label(control_frame, text="0", font=('Arial', 9, 'bold'))
    gripper_val_label.grid(row=row, column=2, sticky=tk.W)
    
    # Multi-camera view
    camera_title = ttk.Label(camera_frame, text="📷 Multi-Camera View (2x2)", font=('Arial', 12, 'bold'))
    camera_title.pack(pady=5)
    
    # Create 2x2 grid for 4 cameras
    camera_grid = ttk.Frame(camera_frame)
    camera_grid.pack(padx=5, pady=5)
    
    # Store camera widgets
    camera_widgets = {}
    
    # Camera display size 
    cam_width, cam_height = 320, 240
    
    # Create placeholder and label for each camera
    camera_keys = ['camera_0', 'camera_1', 'camera_2', 'camera_3']
    camera_positions = [(0, 0), (0, 1), (1, 0), (1, 1)]
    
    for key, (cam_row, cam_col) in zip(camera_keys, camera_positions):
        cam_info = robot_node.cameras[key]
        
        # Frame for each camera
        cam_container = ttk.LabelFrame(camera_grid, text=cam_info['name'], padding="5")
        cam_container.grid(row=cam_row, column=cam_col, padx=5, pady=5, sticky=(tk.W, tk.E, tk.N, tk.S))
        
        # Create placeholder
        placeholder_img = PILImage.new('RGB', (cam_width, cam_height), color='#2d2d2d')
        placeholder_photo = ImageTk.PhotoImage(placeholder_img)
        
        cam_label = tk.Label(cam_container, image=placeholder_photo, 
                            bg='gray20', width=cam_width, height=cam_height)
        cam_label.image = placeholder_photo
        cam_label.pack()
        
        camera_widgets[key] = cam_label
    
    # Control buttons frame
    controls_frame = ttk.Frame(camera_frame)
    controls_frame.pack(pady=10)
    
    # Sequence buttons grid
    seq_frame = ttk.Frame(controls_frame)
    seq_frame.pack(pady=5, fill=tk.X)
    
    # Play sequence button
    def play_sequence():
        """Execute AR tag pick sequence"""
        if not robot_node.is_homed:
            robot_node.get_logger().warn('Cannot play sequence - robot not ready')
            return
        if robot_node.executing_pick_sequence:
            robot_node.get_logger().warn('Pick sequence already running')
            return
        robot_node.get_logger().info('Starting AR tag pick sequence...')
        robot_node.execute_pick_sequence()
    
    # Mini test button
    def mini_test_sequence():
        """Mini test: scan and pick up object"""
        robot_node.execute_mini_test_sequence()
    
    # Fridge button
    def fridge_sequence():
        """Execute Fridge waypoint sequence"""
        robot_node.execute_waypoint_batch1()
    
    # Stop button
    def stop_sequence():
        """Stop any running sequence"""
        robot_node.stop_sequence()
    
    # Row 1: Play Sequence & Mini Test
    play_btn = ttk.Button(seq_frame, text="Sequence", command=play_sequence, width=10)
    play_btn.grid(row=0, column=0, padx=2, pady=2)
    
    mini_btn = ttk.Button(seq_frame, text="Test", command=mini_test_sequence, width=10)
    mini_btn.grid(row=0, column=1, padx=2, pady=2)
    
    # Row 2: Fridge & STOP
    fridge_btn = ttk.Button(seq_frame, text="Fridge", command=fridge_sequence, width=10)
    fridge_btn.grid(row=1, column=0, padx=2, pady=2)
    
    style = ttk.Style()
    style.configure('Stop.TButton', foreground='red', font=('Arial', 9, 'bold'))
    stop_btn = ttk.Button(seq_frame, text="STOP", command=stop_sequence, width=10, style='Stop.TButton')
    stop_btn.grid(row=1, column=1, padx=2, pady=2)
    
    # Center the grid
    seq_frame.columnconfigure(0, weight=1)
    seq_frame.columnconfigure(1, weight=1)
    
    # AR tag detection 
    ttk.Separator(controls_frame, orient='horizontal').pack(pady=5, fill=tk.X)

    ar_frame = ttk.Frame(controls_frame)
    ar_frame.pack(pady=3, fill=tk.X)
    
    ar_tag_status = ttk.Label(ar_frame, text="AR: OFF", font=('Arial', 9), foreground='gray')
    ar_tag_status.pack(side=tk.LEFT, padx=5)
    
    def toggle_ar_tag_detection():
        """Toggle AR tag detection on/off"""
        new_state = not robot_node.ar_tag_enabled
        if robot_node.enable_ar_tag_detection(new_state):
            if new_state:
                ar_tag_btn.config(text="Stop")
                ar_tag_status.config(text="AR: ON", foreground='green')
            else:
                ar_tag_btn.config(text="Detect")
                ar_tag_status.config(text="AR: OFF", foreground='gray')
    
    ar_tag_btn = ttk.Button(ar_frame, text="Detect", command=toggle_ar_tag_detection, width=8)
    ar_tag_btn.pack(side=tk.RIGHT, padx=5)
    
    # Set up callback so sequences can update the UI when AR tag state changes
    def update_ar_tag_ui(enabled):
        """Update AR tag UI elements when state changes (called from sequence)"""
        if enabled:
            ar_tag_btn.config(text="Stop")
            ar_tag_status.config(text="AR: ON", foreground='green')
        else:
            ar_tag_btn.config(text="Detect")
            ar_tag_status.config(text="AR: OFF", foreground='gray')
    
    robot_node.ar_tag_ui_callback = update_ar_tag_ui
    
    # Update function
    last_capture_time = [0]
    
    def update_labels():
        # Safety check - don't update until all widgets are created
        if not widgets_initialized['ready']:
            root.after(100, update_labels)
            return
        
        # Update robot service status
        if robot_node.robot_service_available:
            robot_service_status.config(text="Robot Service Connected", foreground='green')
        else:
            robot_service_status.config(text="Robot Service Disconnected", foreground='red')
        
        # Update joint value labels
        for i, (slider, label) in enumerate(zip(sliders, value_labels)):
            rad_val = slider.get()
            deg_val = rad_val * 180 / 3.14159
            label.config(text=f"{deg_val:.1f}°")
        
        # Update live joint info
        if robot_node.current_positions is not None:
            for i, info_label in enumerate(info_labels):
                pos_deg = robot_node.current_positions[i] * 180 / 3.14159
                vel = robot_node.current_velocities[i] if robot_node.current_velocities is not None else 0.0
                effort = robot_node.current_efforts[i] if robot_node.current_efforts is not None else 0.0
                
                info_text = f"Pos: {pos_deg:6.1f}° | Vel: {vel:6.2f} rad/s | Effort: {effort:6.1f} Nm"
                info_label.config(text=info_text)
        
        gripper_val = gripper_slider.get()
        gripper_val_label.config(text=f"{int(gripper_val)}")
        
        # Update homing status
        if robot_node.is_homing:
            homing_status.config(text="Homing to zero position...", foreground='orange')
            for slider in sliders:
                slider.config(state='disabled')
            zero_btn.config(state='disabled')
        elif robot_node.is_homed:
            homing_status.config(text="Ready!", foreground='green')
            
            # Sync sliders with robot's current position on first ready 
            if not sliders_synced['done'] and robot_node.current_positions is not None:
                for i, slider in enumerate(sliders):
                    slider.set(robot_node.current_positions[i])
                sliders_synced['done'] = True
                robot_node.get_logger().info('Sliders synced with robot current position')
            
            for slider in sliders:
                slider.config(state='normal')
            gripper_slider.config(state='normal')
            zero_btn.config(state='normal')
        else:
            homing_status.config(text="Checking home position...", foreground='orange')
            for slider in sliders:
                slider.config(state='disabled')
            zero_btn.config(state='disabled')
        
        # Update all 4 camera displays
        updated_cameras = 0
        for key, cam_label in camera_widgets.items():
            cam_info = robot_node.cameras[key]
            try:
                if cam_info['frame'] is not None:
                    # Normal case; display the frame
                    pil_img = PILImage.fromarray(cam_info['frame'])
                else:
                    # Camera disconnected - show black screen
                    pil_img = PILImage.new('RGB', (cam_width, cam_height), color='black')
                
                # Resize to fit 2x2 grid
                try:
                    pil_img = pil_img.resize((cam_width, cam_height), PILImage.Resampling.LANCZOS)
                except AttributeError:
                    pil_img = pil_img.resize((cam_width, cam_height), PILImage.LANCZOS)
                
                photo = ImageTk.PhotoImage(pil_img)
                cam_label.config(image=photo)
                cam_label.image = photo
                updated_cameras += 1
            except Exception as e:
                # Log GUI update errors
                print(f"GUI update error for {key}: {e}")
        
        # Update recording info and timer
        # Update at 30 Hz for smooth video
        root.after(33, update_labels)
    
    # "Go to Zero" button
    def go_to_zero():
        for slider in sliders:
            slider.set(0.0)
        robot_node.target_positions = [0.0] * 6
        robot_node.pending_command = True
    
    zero_btn = ttk.Button(control_frame, text="Go to Zero Position", command=go_to_zero)
    zero_btn.grid(row=row+1, column=0, columnspan=3, pady=15)
    
    # Homing status
    homing_status = ttk.Label(
        control_frame,
        text="Waiting for joint states...",
        font=('Arial', 11, 'bold'),
        foreground='orange'
    )
    homing_status.grid(row=row+2, column=0, columnspan=3, pady=5)
    
    # Info label
    info_label = ttk.Label(
        control_frame,
        text="Ultra-Safe: 800ms cooldown + 400ms stability\n📷 4 Cameras @ 30 Hz | AR Tag Pick & Place",
        font=('Arial', 8),
        foreground='red'
    )
    info_label.grid(row=row+3, column=0, columnspan=3, pady=5)
    
    # Status labels
    gripper_status_text = "Gripper Ready" if robot_node.gripper_initialized else "Gripper Disabled"
    gripper_status_color = 'green' if robot_node.gripper_initialized else 'orange'
    
    gripper_status = ttk.Label(
        control_frame,
        text=gripper_status_text,
        font=('Arial', 9),
        foreground=gripper_status_color
    )
    gripper_status.grid(row=row+4, column=0, columnspan=3)
    
    camera_status = ttk.Label(
        control_frame,
        text="4 Cameras Ready (USB)",
        font=('Arial', 9),
        foreground='green'
    )
    camera_status.grid(row=row+5, column=0, columnspan=3)
    
    # All widgets created - safe to start updates
    widgets_initialized['ready'] = True
    
    # Initialize USB cameras
    robot_node.init_cameras()
    
    # Start label updates
    update_labels()
    
    def on_closing():
        if not hasattr(robot_node, '_cleanup_done'):
            robot_node._cleanup_done = False
        
        if robot_node._cleanup_done:
            return  
        
        robot_node._cleanup_done = True
        print("Shutting down gracefully...")
        
        try:
            # Stop recording if active
            if robot_node.is_recording:
                robot_node.stop_recording()
        except Exception as e:
            print(f"Recording stop error: {e}")
        
        try:
            # Shutdown ROS node first to stop threads
            robot_node.shutdown()
        except Exception as e:
            print(f"Node shutdown error: {e}")
        
        try:
            # Give threads time to exit cleanly
            time.sleep(1.0)
        except:
            pass
        
        print("Final cleanup...")
        
        try:
            # Cleanup cameras
            robot_node.cleanup_cameras()
        except Exception as e:
            print(f"Camera cleanup error: {e}")
        
        try:
            # Destroy node
            robot_node.destroy_node()
        except Exception as e:
            print(f"Destroy node error: {e}")
        
        try:
            # Shutdown ROS
            rclpy.shutdown()
        except Exception as e:
            print(f"ROS shutdown error: {e}")
        
        try:
            # Destroy GUI last
            root.quit()
            root.destroy()
        except Exception as e:
            print(f"GUI destroy error: {e}")
    
    root.protocol("WM_DELETE_WINDOW", on_closing)
    
    return root


def main(args=None):
    rclpy.init(args=args)
    
    robot_node = RobotJointGUIRecorder()
    
    # Spin ROS in separate thread
    spin_thread = threading.Thread(target=lambda: rclpy.spin(robot_node), daemon=True)
    spin_thread.start()
    
    # Create and run GUI
    root = create_gui(robot_node)
    
    try:
        root.mainloop()
    except KeyboardInterrupt:
        print("\nKeyboard interrupt received")
    except Exception as e:
        print(f"Main loop error: {e}")
    finally:
        # Check if cleanup already done in on_closing()
        if hasattr(robot_node, '_cleanup_done') and robot_node._cleanup_done:
            print("Cleanup already completed in on_closing()")
        else:
            # Fallback cleanup if on_closing() wasn't called
            print("Final cleanup (fallback)...")
            try:
                if robot_node.running:
                    robot_node.shutdown()
                    time.sleep(1.0)
            except Exception as e:
                print(f"Shutdown error: {e}")
            
            try:
                robot_node.cleanup_cameras()
            except Exception as e:
                print(f"Camera cleanup error: {e}")
            
            try:
                robot_node.destroy_node()
            except Exception as e:
                print(f"Destroy node error: {e}")
            
            try:
                rclpy.shutdown()
            except Exception as e:
                print(f"ROS shutdown error: {e}")


if __name__ == '__main__':
    main()

