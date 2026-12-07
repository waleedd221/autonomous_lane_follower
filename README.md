
# Autonomous Lane Follower — Auto_robot

MCT443s Design of Autonomous Systems Course Project.

## Project Overview

Four-wheel differential-drive autonomous mobile robot designed for lane following and obstacle avoidance using ROS 2 and Gazebo Sim.

## Sensors
- RGB camera for lane detection
- MPU6050 IMU for orientation estimation
- ToF sensor for obstacle detection
- Wheel joint states for odometry

## Simulation Tasks

**Task 1:** Follow a straight 10 m single lane (40 cm wide).

**Task 2:** Navigate two lanes, avoiding obstacles at 4 m in the right lane and 8 m in the left lane.

## Build

```bash
cd ~/Auto_robot_ws
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Launch Task 1

```bash
ros2 launch auto_robot simulation.launch.py task:=1
```

## Launch Task 2

```bash
ros2 launch auto_robot simulation.launch.py task:=2
```

## Manual Drive Test

```bash
python3 src/auto_robot/scripts/drive_test.py --linear 0.05 --seconds 2
```

## Project Structure

- `src/auto_robot/urdf/` — Robot description
- `src/auto_robot/meshes/` — SolidWorks STL models
- `src/auto_robot/worlds/` — Gazebo lane environments
- `src/auto_robot/launch/` — ROS 2 launch files
- `src/auto_robot/config/` — ROS–Gazebo bridge configuration
- `src/auto_robot/scripts/` — Testing and control scripts

