#!/usr/bin/env python3
"""
Launch the 4 ESP32 micro-ROS hardware bridge nodes (+ optional static sensor TFs).

Arguments:
  publish_static_tf := true | false   (default: true)
  params_file       := <path to hardware_params.yaml>
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('auto_robot_hardware'),
        'config',
        'hardware_params.yaml',
    )
    params_file = LaunchConfiguration('params_file')
    publish_static_tf = LaunchConfiguration('publish_static_tf')

    bridge_nodes = [
        Node(
            package='auto_robot_hardware',
            executable='wheel_cmd_node',
            name='wheel_cmd_node',
            output='screen',
            parameters=[params_file, {'use_sim_time': False}],
        ),
        Node(
            package='auto_robot_hardware',
            executable='joint_state_bridge_node',
            name='joint_state_bridge_node',
            output='screen',
            parameters=[params_file, {'use_sim_time': False}],
        ),
        Node(
            package='auto_robot_hardware',
            executable='imu_bridge_node',
            name='imu_bridge_node',
            output='screen',
            parameters=[params_file, {'use_sim_time': False}],
        ),
        Node(
            package='auto_robot_hardware',
            executable='tof_bridge_node',
            name='tof_bridge_node',
            output='screen',
            parameters=[params_file, {'use_sim_time': False}],
        ),
        # Static transforms matching auto_robot.urdf (no Gazebo/modelling pkg needed on Pi)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imu_static_tf',
            condition=IfCondition(publish_static_tf),
            arguments=[
                '--x', '0.002866', '--y', '0.039317', '--z', '-0.010671',
                '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                '--frame-id', 'base_link', '--child-frame-id', 'imu_link',
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tof_static_tf',
            condition=IfCondition(publish_static_tf),
            arguments=[
                '--x', '0.20469', '--y', '0.0024073', '--z', '-0.024674',
                '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                '--frame-id', 'base_link', '--child-frame-id', 'tof_link',
            ],
        ),
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            'publish_static_tf',
            default_value='true',
            description='Publish static base_link -> imu_link and base_link -> tof_link TFs',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Path to hardware_params.yaml',
        ),
        *bridge_nodes,
    ])
