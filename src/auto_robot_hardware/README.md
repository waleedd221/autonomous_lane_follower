# `auto_robot_hardware`

Lightweight ROS 2 Jazzy bridge package connecting the **ESP32 (`micro-ROS`)** low-level raw topics to the **Raspberry Pi 5** high-level `auto_robot` stack — with **zero Gazebo / `auto_robot_modelling` dependencies**.

## Topic Contract (ESP32 ↔ Raspberry Pi)

| Direction | Low-Level Topic | Low-Level Msg | High-Level Node | High-Level Topic | High-Level Msg |
|---|---|---|---|---|---|
| Pi → ESP32 | `/wheel_cmd` | `std_msgs/msg/Float32MultiArray` `[FL, RL, FR, RR]` **`rad/s`** | `wheel_cmd_node` | subscribes `/cmd_vel`, `/robot/estop` | `Twist`, `Bool` |
| ESP32 → Pi | `/wheel_angles_raw` | `std_msgs/msg/Float32MultiArray` `[FL, RL, FR, RR]` **`rad`** | `joint_state_bridge_node` | `/joint_states` | `sensor_msgs/msg/JointState` |
| ESP32 → Pi | `/imu/raw` | `std_msgs/msg/Float32MultiArray` `[ax, ay, az, gx, gy, gz]` (`m/s²`, `rad/s`, pre-calibrated on ESP32) | `imu_bridge_node` | `/imu` | `sensor_msgs/msg/Imu` |
| ESP32 → Pi | `/tof/raw` | `std_msgs/msg/Int32` (distance in **`mm`**) | `tof_bridge_node` | `/tof/scan` | `sensor_msgs/msg/LaserScan` |

* ESP32 subscriptions use `SensorDataQoS` (`BEST_EFFORT`) so both `RELIABLE` and `BEST_EFFORT` `micro-ROS` publishers connect automatically.
* All topic names, wheel/IMU polarity signs, `wheel_radius` (`0.034 m`), `wheel_separation` (`0.2697 m`), and ToF bounds are configured in [`config/hardware_params.yaml`](config/hardware_params.yaml).

## Running on Raspberry Pi 5

```bash
# Terminal 1: micro-ROS agent (ESP32 over USB)
source /opt/ros/jazzy/setup.bash
source ~/microros_ws/install/setup.bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200

# Terminal 2: Real-robot stack (bridges + localization + perception + lane follower + camera)
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/setup.bash
source ~/Auto_robot_ws/install/setup.bash
ros2 launch auto_robot_hardware real_robot.launch.py task:=2
```

To run only the 4 hardware bridges + static sensor TFs (`base_link -> imu_link`, `base_link -> tof_link`):

```bash
ros2 launch auto_robot_hardware hardware_bridge.launch.py
```
