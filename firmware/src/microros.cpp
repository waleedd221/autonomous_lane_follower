#include <Arduino.h>
#include "microros.h"
#include <micro_ros_platformio.h>
#include <rosidl_runtime_c/string_functions.h>
#include <rosidl_runtime_c/primitives_sequence_functions.h>

// ROS 2 entities
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;

rcl_publisher_t tof_pub;
rcl_publisher_t odom_pub;
rcl_publisher_t imu_pub;
rcl_subscription_t cmd_vel_sub;
rclc_executor_t executor;

// ROS messages
sensor_msgs__msg__LaserScan tof_msg;
geometry_msgs__msg__Twist cmd_vel_msg;
nav_msgs__msg__Odometry odom_msg;
sensor_msgs__msg__Imu imu_msg;

// Protect ROS middleware access between FreeRTOS tasks
SemaphoreHandle_t ros_mutex;

// Error handling
#define RCCHECK(fn) { \
    rcl_ret_t rc = fn; \
    if (rc != RCL_RET_OK) { \
        error_loop(); \
    } \
}

void error_loop()
{
    while (1) {
        delay(100);
    }
}

// Timestamp helper
void update_stamp(builtin_interfaces__msg__Time *stamp)
{
    uint32_t now = millis();

    stamp->sec = now / 1000;
    stamp->nanosec = (now % 1000) * 1000000;
}

void initialize_messages()
{
    // ---------------- TOF / LaserScan ----------------

    sensor_msgs__msg__LaserScan__init(&tof_msg);

    rosidl_runtime_c__String__assign(
        &tof_msg.header.frame_id, "tof_link"
    );

    tof_msg.angle_min = -1.57f;
    tof_msg.angle_max = 1.57f;
    tof_msg.angle_increment = 0.785f;

    tof_msg.time_increment = 0.001f;
    tof_msg.scan_time = 0.1f;

    tof_msg.range_min = 0.05f;
    tof_msg.range_max = 5.0f;

    // Five dummy distance measurements
    rosidl_runtime_c__float__Sequence__init(
        &tof_msg.ranges, 5
    );

    rosidl_runtime_c__float__Sequence__init(
        &tof_msg.intensities, 0
    );

    // ---------------- CMD_VEL / Twist ----------------

    geometry_msgs__msg__Twist__init(&cmd_vel_msg);

    // ---------------- ODOM / Odometry ----------------

    nav_msgs__msg__Odometry__init(&odom_msg);

    rosidl_runtime_c__String__assign(
        &odom_msg.header.frame_id, "odom"
    );

    rosidl_runtime_c__String__assign(
        &odom_msg.child_frame_id, "base_link"
    );

    // ---------------- IMU ----------------

    sensor_msgs__msg__Imu__init(&imu_msg);

    rosidl_runtime_c__String__assign(
        &imu_msg.header.frame_id, "imu_link"
    );

    // Orientation covariance = unknown initially
    imu_msg.orientation_covariance[0] = -1.0;

}

void initialize_publishers()
{
    // Initialize publishers
    RCCHECK(rclc_publisher_init_default(
        &tof_pub,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(
            sensor_msgs, msg, LaserScan
        ),
        "/tof/scan"
    ));

    RCCHECK(rclc_publisher_init_default(
        &odom_pub,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(
            nav_msgs, msg, Odometry
        ),
        "/odom_raw"
    ));

    RCCHECK(rclc_publisher_init_default(
        &imu_pub,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(
            sensor_msgs, msg, Imu
        ),
        "/imu/data"
    ));
}

void cmd_vel_callback(const void * message)
{
    const geometry_msgs__msg__Twist * cmd_vel =
        (const geometry_msgs__msg__Twist *)message;
    (void)cmd_vel;
    // Add cmd_vel handling logic here.
}

void initialize_subscribers()
{
    RCCHECK(rclc_subscription_init_default(
        &cmd_vel_sub,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(
            geometry_msgs, msg, Twist
        ),
        "/cmd_vel"
    ));

    RCCHECK(rclc_executor_init(
        &executor,
        &support.context,
        1,
        &allocator
    ));

    RCCHECK(rclc_executor_add_subscription(
        &executor,
        &cmd_vel_sub,
        &cmd_vel_msg,
        &cmd_vel_callback,
        ON_NEW_DATA
    ));
}

void spin_microros_executor()
{
    xSemaphoreTake(ros_mutex, portMAX_DELAY);
    RCCHECK(rclc_executor_spin_some(
        &executor,
        RCL_MS_TO_NS(10)
    ));
    xSemaphoreGive(ros_mutex);
}

void initialize_microros_node()
{
    // Initialize micro-ROS serial transport
    set_microros_serial_transports(Serial);

    delay(2000);

    allocator = rcl_get_default_allocator();

    while (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK)
    {
        delay(200);
    }

    RCCHECK(rclc_node_init_default(
        &node,
        "esp32_node",
        "",
        &support
    ));
}