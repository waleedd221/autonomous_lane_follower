#pragma once

#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>

#include <sensor_msgs/msg/laser_scan.h>
#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/imu.h>

void error_loop();
void update_stamp(builtin_interfaces__msg__Time *stamp);
void initialize_messages();
void initialize_publishers();
void initialize_microros_node();