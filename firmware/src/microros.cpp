#include <Arduino.h>
#include <math.h>
#include "microros.h"
#include <micro_ros_platformio.h>
#include <rosidl_runtime_c/primitives_sequence_functions.h>
#include <rosidl_runtime_c/string_functions.h>
#include <HiwonderMotorDriver.h>

// ROS 2 entities
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;

rcl_publisher_t tof_pub;
rcl_publisher_t wheel_angles_pub;
rcl_publisher_t imu_pub;
rcl_publisher_t diagnostics_pub;
rcl_subscription_t wheel_cmd_sub;
rclc_executor_t executor;

// ROS messages
std_msgs__msg__Int32 tof_msg;
std_msgs__msg__Float32MultiArray wheel_angles_msg;
std_msgs__msg__Float32MultiArray imu_msg;
std_msgs__msg__Float32MultiArray wheel_cmd_msg;
std_msgs__msg__String diagnostics_msg;

// Mutexes
SemaphoreHandle_t ros_mutex = NULL;
SemaphoreHandle_t cmd_mutex = NULL;

// Shared velocity setpoints [M1(FL), M2(FR), M3(RL), M4(RR)] in rad/s
extern double wheel_velocity_setpoints[4];
extern uint32_t last_wheel_cmd_ms;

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

void publish_diagnostic(const char * text)
{
    if (ros_mutex == NULL) {
        return;
    }
    xSemaphoreTake(ros_mutex, portMAX_DELAY);
    if (rosidl_runtime_c__String__assign(&diagnostics_msg.data, text)) {
        (void)rcl_publish(&diagnostics_pub, &diagnostics_msg, NULL);
    }
    xSemaphoreGive(ros_mutex);
}

void initialize_messages()
{
    std_msgs__msg__Int32__init(&tof_msg);

    std_msgs__msg__Float32MultiArray__init(&wheel_angles_msg);
    rosidl_runtime_c__float__Sequence__init(&wheel_angles_msg.data, 4);

    std_msgs__msg__Float32MultiArray__init(&imu_msg);
    rosidl_runtime_c__float__Sequence__init(&imu_msg.data, 6);

    std_msgs__msg__Float32MultiArray__init(&wheel_cmd_msg);
    rosidl_runtime_c__float__Sequence__init(&wheel_cmd_msg.data, 4);

    std_msgs__msg__String__init(&diagnostics_msg);
    rosidl_runtime_c__String__assign(
        &diagnostics_msg.data, "micro-ROS node initialized"
    );
}

void initialize_publishers()
{
    // Match Pi bridge qos_profile_sensor_data (BEST_EFFORT)
    RCCHECK(rclc_publisher_init_best_effort(
        &tof_pub,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
        "/tof/raw"
    ));

    RCCHECK(rclc_publisher_init_best_effort(
        &wheel_angles_pub,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
        "/wheel_angles_raw"
    ));

    RCCHECK(rclc_publisher_init_best_effort(
        &imu_pub,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
        "/imu/raw"
    ));

    RCCHECK(rclc_publisher_init_default(
        &diagnostics_pub,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
        "/diagnostics"
    ));

    (void)rcl_publish(&diagnostics_pub, &diagnostics_msg, NULL);
}

void wheel_cmd_callback(const void * message)
{
    const std_msgs__msg__Float32MultiArray * wheel_cmd =
        (const std_msgs__msg__Float32MultiArray *)message;

    if (wheel_cmd->data.size < 4) {
        return;
    }

    // Pi sends [FL, RL, FR, RR] in rad/s; map to motor channels [M1=FL, M2=FR, M3=RL, M4=RR]
    float fl = wheel_cmd->data.data[0];
    float rl = wheel_cmd->data.data[1];
    float fr = wheel_cmd->data.data[2];
    float rr = wheel_cmd->data.data[3];

    if (!isfinite(fl) || !isfinite(rl) || !isfinite(fr) || !isfinite(rr)) {
        fl = rl = fr = rr = 0.0f;
    }

    if (cmd_mutex != NULL && xSemaphoreTake(cmd_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        wheel_velocity_setpoints[0] = fl; // M1: FrontLeft
        wheel_velocity_setpoints[1] = fr; // M2: FrontRight
        wheel_velocity_setpoints[2] = rl; // M3: RearLeft
        wheel_velocity_setpoints[3] = rr; // M4: RearRight
        last_wheel_cmd_ms = millis();
        xSemaphoreGive(cmd_mutex);
    }
}

void initialize_subscribers()
{
    // Match Pi WheelCmdNode publisher (RELIABLE)
    RCCHECK(rclc_subscription_init_default(
        &wheel_cmd_sub,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
        "/wheel_cmd"
    ));

    RCCHECK(rclc_executor_init(
        &executor,
        &support.context,
        1,
        &allocator
    ));

    RCCHECK(rclc_executor_add_subscription(
        &executor,
        &wheel_cmd_sub,
        &wheel_cmd_msg,
        &wheel_cmd_callback,
        ON_NEW_DATA
    ));
}

void spin_microros_executor()
{
    xSemaphoreTake(ros_mutex, portMAX_DELAY);
    rcl_ret_t rc = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
    xSemaphoreGive(ros_mutex);
    (void)rc; // RCL_RET_TIMEOUT is normal when no new /wheel_cmd arrived
}

void initialize_microros_node()
{
    set_microros_serial_transports(Serial);
    delay(2000);

    allocator = rcl_get_default_allocator();

    while (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK) {
        delay(200);
    }

    RCCHECK(rclc_node_init_default(
        &node,
        "esp32_node",
        "",
        &support
    ));
}