from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'auto_robot_hardware'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='auto_robot_team',
    maintainer_email='wmm2helmy@gmail.com',
    description='Hardware bridge nodes between ESP32 micro-ROS raw topics and auto_robot high-level ROS 2 nodes',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'wheel_cmd_node = auto_robot_hardware.wheel_cmd_node:main',
            'joint_state_bridge_node = auto_robot_hardware.joint_state_bridge_node:main',
            'imu_bridge_node = auto_robot_hardware.imu_bridge_node:main',
            'tof_bridge_node = auto_robot_hardware.tof_bridge_node:main',
        ],
    },
)
