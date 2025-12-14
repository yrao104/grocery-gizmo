#!/usr/bin/env python3
"""
Launch file for entire GroceryGizmo system on TM5-700 robot
Runs all nodes required for full autonomous pipeline
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.actions import OpaqueFunction
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder
import os


def launch_setup(context, *args, **kwargs):
    """Appends all nodes required to run to launch full project pipeline"""
    robot_ip = LaunchConfiguration('robot_ip').perform(context)
    enable_realsense = LaunchConfiguration('enable_realsense').perform(context)
    
    nodes = []
    
    # TM5-700 controller
    tm_driver_node = Node(
        package='tm_driver',
        executable='tm_driver',
        name='tm_driver',
        arguments=['robot_ip:=' + robot_ip],
        output='screen'
    )
    nodes.append(tm_driver_node)
    
    # TF tree for robot state
    urdf_file = os.path.join(
        FindPackageShare('tm_description').find('tm_description'),
        'urdf',
        'tm5x-700-nominal.urdf'
    )
    
    with open(urdf_file, 'r') as f:
        robot_description = f.read()
    
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'publish_frequency': 100.0,
            'use_sim_time': False,
        }],
        remappings=[
            ('/joint_states', '/joint_states'),
        ]
    )
    nodes.append(robot_state_publisher_node)
    
    # Camera to flange transform
    camera_static_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_to_flange_broadcaster',
        arguments=[
            '0.05', '0.05', '0.152',
            '1.5708', '-1.5708', '3.1416',
            'flange',
            'camera_link'
        ]
    )
    nodes.append(camera_static_tf_node)
    
    # RealSense camera
    if enable_realsense == 'true':
        realsense_node = Node(
            package='realsense2_camera',
            executable='realsense2_camera_node',
            name='realsense2_camera_node',
            parameters=[{
                'rgb_camera.color_profile': '1920x1080x30',
                'depth_module.depth_profile': '848x480x30',
                'depth_module.infra_profile': '848x480x30',
                'enable_color': True,
                'enable_depth': True,
                'enable_infra1': True,
                'pointcloud.enable': False,
                'align_depth.enable': False
            }],
            output='screen'
        )
        nodes.append(realsense_node)
    
    # AR tag detection
    ar_tag_detector_node = Node(
        package='tm5_grocery_gizmo',
        executable='ar_tag_detector_service',
        name='ar_tag_detector_service',
        output='screen',
        parameters=[{
            'marker_size': 0.06,
            'aruco_dict': 'DICT_4X4_50',
        }]
    )
    nodes.append(ar_tag_detector_node)
    
    # MoveIt for planning & IK
    moveit_config = MoveItConfigsBuilder("tm5x-700", package_name="tm5x-700_moveit_config").to_moveit_configs()
    
    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            moveit_config.to_dict(),
            {'use_sim_time': False},
        ],
    )
    nodes.append(move_group_node)
    
    # GUI for monitoring joint positions & interacting with robot
    robot_gui_node = Node(
        package='tm5_grocery_gizmo',
        executable='robot_gui_recorder',
        name='robot_gui_recorder',
        output='screen',
        emulate_tty=True
    )
    nodes.append(robot_gui_node)
    
    return nodes


def generate_launch_description():
    """Declares runtime arguments and runs all necessary nodes to launch pipeline"""
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_ip',
            default_value='169.254.242.84',
            description='IP address of the TM5-700 robot'
        ),
        DeclareLaunchArgument(
            'enable_realsense',
            default_value='true',
            description='Enable RealSense camera node'
        ),
        OpaqueFunction(function=launch_setup)
    ])
