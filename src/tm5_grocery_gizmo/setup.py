from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'tm5_grocery_gizmo'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='arya',
    maintainer_email='arya@todo.todo',
    description='Custom applications for TM5-700 robot',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'save_camera_images = tm5_grocery_gizmo.camera_image_saver:main',
            'gripper_control = tm5_grocery_gizmo.robotiq_gripper_control:main',
            'gripper_tmscript = tm5_grocery_gizmo.robotiq_gripper_tmscript:main',
            'gripper_variable = tm5_grocery_gizmo.robotiq_gripper_variable:main',
            'gripper_position_control = tm5_grocery_gizmo.robotiq_gripper_position_control:main',
            'robot_gui = tm5_grocery_gizmo.robot_joint_gui:main',
            'robot_gui_smooth = tm5_grocery_gizmo.robot_joint_gui_smooth:main',
            'robot_gui_camera = tm5_grocery_gizmo.robot_joint_gui_camera:main',
            'robot_gui_leader = tm5_grocery_gizmo.robot_joint_gui_leader:main',
            'robot_gui_recorder = tm5_grocery_gizmo.robot_joint_gui_recorder:main',
            'ar_tag_detector_service = tm5_grocery_gizmo.ar_tag_detector_service:main',
        ],
    },
)
