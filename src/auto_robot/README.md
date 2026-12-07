# Auto_robot — ROS 2 / Gazebo Sim

A **separate project** from the inspection robot. This package combines your
new SolidWorks URDF/STLs with two Gazebo worlds built to match the uploaded
**Design of Autonomous Systems Course Project v1.0**, Section 4.

## Course task requirements implemented in the worlds

| | Task 1 | Task 2 |
|---|---|---|
| Course length | 10 m | 10 m |
| Lane | One 0.40-m lane | Two adjacent 0.40-m lanes |
| Black tape | Two edges | Three lines (outer edges + center divider) |
| Obstacles | None | Cardboard boxes: right x=4m, left x=8m |
| Spawn | x=0.30 m, y=0 | x=0.30 m, y=-0.20 m (right lane) |

Course stipulates 30 cm max vehicle width: STL bounding-box geometry measures
**29.71 cm wide** (including wheels), and **41.49 cm long**. Actual manufacturing
fit should be verified independently.

## Contents

```
auto_robot/
  meshes/              8 original SolidWorks STL files (unchanged)
  urdf/                auto_robot.urdf (ROS2 Gazebo-ready)
  worlds/              task1_lanes.sdf, task2_lanes.sdf
  launch/              simulation.launch.py, display.launch.py
  config/              bridge.yaml
  scripts/             drive_test.py, lane_debug.py
  reference/           unmodified ROS1 SolidWorks URDF, original joint names
  package.xml, CMakeLists.txt, README.md
```

## Installation (new workspace, not the inspection project)

```bash
mkdir -p ~/auto_robot_ws/src
cp -r auto_robot ~/auto_robot_ws/src/
source /opt/ros/$ROS_DISTRO/setup.bash
cd ~/auto_robot_ws
colcon build --symlink-install --packages-select auto_robot
source install/setup.bash
```

Required ROS packages: `ros_gz_sim`, `ros_gz_bridge`, `robot_state_publisher`,
`joint_state_publisher_gui`, `rviz2`, and `rclpy`. Optional lane debug needs
OpenCV and cv_bridge (`sudo apt install python3-opencv ros-${ROS_DISTRO}-cv-bridge`).
Use a ROS2 + Gazebo Sim pairing supported by your OS and distro.

## Launch simulations

```bash
source ~/auto_robot_ws/install/setup.bash
ros2 launch auto_robot simulation.launch.py task:=1
```

To launch obstacle/lane-switching task:

```bash
ros2 launch auto_robot simulation.launch.py task:=2
```

Shut down the first Gazebo session before launching the other task. A single
ROS 2 launch starts the correct world, state publisher, bridge, and auto-spawn.
If it doesn't spawn, **verify the world name and model manually**:

```bash
gz service -l | grep /create
ros2 run ros_gz_sim create -world lane_task_2 -name manual_auto_robot \
  -file $(ros2 pkg prefix --share auto_robot)/urdf/auto_robot.urdf \
  -x 0.3 -y -0.2 -z 0.085
```

## RViz alone (does not run Gazebo)

```bash
ros2 launch auto_robot display.launch.py
```

Set RViz Fixed Frame to `base_link`; add RobotModel if necessary.

## ROS 2 simulation topics

| Topic | Message | Purpose |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Drive command |
| `/odom` | `nav_msgs/Odometry` | Differential odometry |
| `/joint_states` | `sensor_msgs/JointState` | Wheel position / speed |
| `/camera/image_raw` | `sensor_msgs/Image` | Camera-based lane detection |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | Camera calibration metadata |
| `/imu` | `sensor_msgs/Imu` | Orientation and angular velocity |
| `/tof/scan` | `sensor_msgs/LaserScan` | Narrow-beam ToF approximation |
| `/clock` | `rosgraph_msgs/Clock` | Simulation time |

`/tof/scan` is an approximate **GPU LiDAR** beam that models a forward range
reading. It does not electrically emulate the VL53L0X chip or I2C bus.
All sensor rates, camera angles and noise settings are starting estimates.
Check whether your installed Gazebo instance publishes each topic with:

```bash
gz topic -l | grep -E 'camera|imu|tof'
ros2 topic list
ros2 topic echo /tof/scan --once
ros2 topic echo /imu --once
```

### Driving (initial open-loop motion only)

```bash
python3 ~/auto_robot_ws/src/auto_robot/scripts/drive_test.py --linear 0.10 --seconds 2
```

For turning: `--linear 0 --angular 0.25 --seconds 1`. The script stops the
robot after the specified number of seconds. Alternatively publish `/cmd_vel`.

### Inspect the camera feed

```bash
ros2 run rqt_image_view rqt_image_view
```

Select `/camera/image_raw`. For a simple black-tape segmentation starting point:

```bash
python3 ~/auto_robot_ws/src/auto_robot/scripts/lane_debug.py
```

View `/lane/debug_image` in rqt_image_view; numerical `/lane/offset_px` is an
**experimental estimate**, not a complete or calibrated lane tracker. Image
segmentation must be tested with the chosen optics, track lighting, and camera
mount tilt. **The vehicle is not yet autonomously completing the tasks.**

## Model corrections from the SolidWorks export

- Changed invalid ROS1 package name `Autonomous Chassis` to `auto_robot`
  (the original ROS1 files are retained in `reference/`).
- Rewrote mesh references to `package://auto_robot/meshes/...`.
- The SolidWorks wheel joint transforms map local +Z to -Y in the robot base.
  Positive angular velocity about -Y made the car roll backward when `/cmd_vel`
  requested positive X motion. All four wheel axes now use `0 0 -1`, so positive
  velocity is about the robot +Y axis and should drive forward along +X.
  This has been verified geometrically; confirm in Gazebo with `drive_test.py`.
- Nonphysical zero mass/inertia for `imu_link` replaced with a small estimate.
- Retained your original CAD visuals and inertial data where valid. Replaced
  collision meshes with primitive cylinders and chassis box for stability.
- Wheel outer radius from STL = **0.034 m**, average lateral separation **0.2697 m**,
  front/rear wheelbase **0.2524 m**. Updated DiffDrive parameters accordingly.
- Preserved your existing fixed camera, ToF, IMU mounting joints.
- Added simulated camera, IMU, ToF and DiffDrive Gazebo plugins, and ROS/GZ bridges.
- Camera is angled down by ~28 degrees to view black tape in front of the vehicle.

**Real hardware note**: Course Section 3.1 says "two DC motors for rear-wheel
drive," whereas the current URDF includes four independently rotating wheels.
This starter models four-wheel skid/differential drive (as in the CAD). If the
team chooses two rear motors plus free front wheels, remove the front joints
from the DiffDrive system and match the mechanical assembly / hardware.

## Remaining coursework (NOT implemented by this starter)

1. Camera calibration and reliable lane marking extraction.
2. IMU + wheel odometry estimation, e.g., an EKF.
3. Feedback steering (PID/Pure Pursuit/Stanley) for Task 1.
4. Sensor-triggered obstacle detection and lane-change state machine for Task 2.
5. Quantitative lane boundary, collision and travel-time tests (three runs).
6. Hardware motor encoder driver, real camera/IMU/ToF, and embedded ROS2 interface.

Avoid using memorized x=4/x=8 obstacle positions to trigger lane changes;
Section 4.2 requires obstacle detection by the robot sensors.

## Troubleshooting

- **Old world:** use only the new `~/auto_robot_ws`; check `task1_lanes.sdf` / `task2_lanes.sdf`
  and `world` name `lane_task_1` / `lane_task_2` in Gazebo Entity Tree.
- **Invisible robot:** verify `package://auto_robot` mesh resolution and
  `GZ_SIM_RESOURCE_PATH`, then inspect server errors; standalone RViz first.
- **Robot splits/flies:** inspect wheel joints, inertial data, collision shapes,
  and physics log; avoid reverting to detailed STL collision meshes.
- **Camera blank or missing:** `gz topic -l | grep camera`, inspect Gazebo sensors
  system, and check bridge message mapping. Downward camera pose may need tuning.
- **Drive backward or spin:** the wheel axes were corrected in this revision.
  If motion is still reversed, check the current installed URDF with `ros2 pkg
  prefix auto_robot`, verify joint states, and make sure no previous Gazebo
  simulation is still running. Test with `--linear 0.05 --seconds 2`.
- **High CPU:** lower camera to 320x240 at 10Hz and ToF to 10Hz.

Simulation files were statically validated, but **not executed inside Gazebo** here.
Verify performance and physical geometry in your own ROS2/Gazebo environment.

## Auto_robot update — drive direction and package name

- All four wheel joint axes changed from `0 0 1` to `0 0 -1`. The URDF
  joint rotations map new local -Z to +Y of `base_link`, making positive wheel
  velocity correspond to rolling forward (+X). This addresses the observed
  backward movement with `--linear 0.10`. The result still needs runtime testing.
- The complete ROS package was renamed from the previous course-specific name
  to `auto_robot`: package manifest, CMake, URDF, Gazebo model, plugin TF topic,
  launch nodes, scripts, mesh URIs and documentation.
- `Auto_robot` is the project folder / display name; ROS packages require a
  lowercase name, hence `auto_robot`. Do not mix the old and new packages in
  the same sourced shell environment.
- This update retains the successful two-world launch configuration and sensor
  plugins. Worlds stay named `lane_task_1` and `lane_task_2`.

### Fresh workspace (recommended)

Extract `Auto_robot/` and run from its directory:

```bash
mkdir -p ~/Auto_robot_ws/src
cp -a auto_robot ~/Auto_robot_ws/src/
cd ~/Auto_robot_ws
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --symlink-install --packages-select auto_robot
source install/setup.bash
ros2 launch auto_robot simulation.launch.py task:=1
```

Test forward (+X) and verify `odom.pose.pose.position.x` increases:

```bash
# Separate sourced terminal, simulation running
python3 ~/Auto_robot_ws/src/auto_robot/scripts/drive_test.py --linear 0.05 --seconds 2
ros2 topic echo /odom --once
```

Do not judge movement by the screen camera angle alone: use the road's +X
axis, odometry, and the robot's front ToF/camera direction.
