#!/usr/bin/env python3
"""
Full Real-Robot Bringup Launch File for Raspberry Pi 5 (NO Gazebo / modelling required).

Starts:
  - auto_robot_hardware: hardware_bridge.launch.py (4 ESP32 micro-ROS bridges + static TFs)
  - auto_robot_localization: localization.launch.py (use_sim_time:=false)
  - auto_robot_perception: lane_detection + obstacle_detection (use_sim_time:=false)
  - auto_robot_navigation: lane_follower.launch.py (use_sim_time:=false)
  - Optional camera_ros (CSI OV5647)
  - Optional micro_ros_agent (serial link to ESP32)

Example:
  ros2 launch auto_robot_hardware real_robot.launch.py task:=2 launch_microros:=true serial_dev:=/dev/ttyUSB0
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _include(package, launch_file, args):
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return GroupAction([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path),
            launch_arguments=args.items(),
        )
    ])


def _make_lane_detection_node(context, *args, **kwargs):
    # Camera mounting, tape thresholds and fisheye calibration of the real robot
    settings = os.path.join(get_package_share_directory('auto_robot_perception'),
                            'config', 'lane_real.yaml')
    params = {'use_sim_time': False}
    cal_file = LaunchConfiguration('calibration_file').perform(context).strip()
    if cal_file:
        params['calibration_file'] = cal_file
    return [
        Node(
            package='auto_robot_perception',
            executable='lane_detection',
            name='lane_detection',
            output='screen',
            parameters=[settings, params],
        )
    ]


def generate_launch_description():
    task = LaunchConfiguration('task')
    ekf_backend = LaunchConfiguration('ekf_backend')
    launch_camera = LaunchConfiguration('launch_camera')
    launch_microros = LaunchConfiguration('launch_microros')
    serial_dev = LaunchConfiguration('serial_dev')
    baudrate = LaunchConfiguration('baudrate')
    trigger_distance = LaunchConfiguration('trigger_distance')

    hardware = _include('auto_robot_hardware', 'hardware_bridge.launch.py', {
        'publish_static_tf': 'true',
    })
    localization = _include('auto_robot_localization', 'localization.launch.py', {
        'use_sim_time': 'false',
        'ekf_backend': ekf_backend,
        'publish_tf': 'true',
        'imu_topic': '/imu',
    })
    obstacle = Node(
        package='auto_robot_perception',
        executable='obstacle_detection',
        name='obstacle_detection',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'trigger_distance': trigger_distance,
            'hysteresis': 0.10,
        }],
    )
    follower = _include('auto_robot_navigation', 'lane_follower.launch.py', {
        'task': task,
        'use_sim_time': 'false',
    })
    camera = Node(
        package='camera_ros',
        executable='camera_node',
        name='camera',
        output='screen',
        condition=IfCondition(launch_camera),
        parameters=[{
            'width': 640,
            'height': 480,
            'format': 'BGR888',
        }],
        remappings=[
            ('~/image_raw', '/camera/image_raw'),
            ('~/camera_info', '/camera/camera_info'),
        ],
    )
    microros = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        name='micro_ros_agent',
        output='screen',
        condition=IfCondition(launch_microros),
        arguments=['serial', '--dev', serial_dev, '-b', baudrate],
    )

    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='2',
                              description='1=lane following, 2=lane switching'),
        DeclareLaunchArgument('ekf_backend', default_value='custom',
                              description="'custom' or 'robot_localization'"),
        DeclareLaunchArgument('launch_camera', default_value='true',
                              description='Launch camera_ros CSI camera node'),
        DeclareLaunchArgument('launch_microros', default_value='false',
                              description='Launch micro_ros_agent serial bridge'),
        DeclareLaunchArgument('serial_dev', default_value='/dev/ttyUSB0',
                              description='Serial port for ESP32 micro-ROS'),
        DeclareLaunchArgument('baudrate', default_value='115200',
                              description='Baudrate for micro_ros_agent serial'),
        DeclareLaunchArgument('trigger_distance', default_value='1.5',
                              description='Obstacle detection trigger distance [m]'),
        DeclareLaunchArgument('calibration_file', default_value='',
                              description="Fisheye calibration YAML path; "
                                          'empty: as in lane_real.yaml'),
        hardware,
        localization,
        OpaqueFunction(function=_make_lane_detection_node),
        obstacle,
        follower,
        camera,
        microros,
    ])
