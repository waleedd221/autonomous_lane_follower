#pragma once

#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <std_msgs/msg/float32_multi_array.h>
#include <std_msgs/msg/int32.h>
#include <std_msgs/msg/string.h>

void error_loop();
void initialize_messages();
void initialize_publishers();
void initialize_subscribers();
void spin_microros_executor();
void initialize_microros_node();