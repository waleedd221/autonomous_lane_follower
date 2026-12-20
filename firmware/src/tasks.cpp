#include <tasks.h>

#define DRIVER_I2C_SDA 26
#define DRIVER_I2C_SCL 25

#define I2C_SDA 22
#define I2C_SCL 21

extern rcl_allocator_t allocator;
extern rclc_support_t support;
extern rcl_node_t node;

extern rcl_publisher_t tof_pub;
extern rcl_publisher_t odom_pub;
extern rcl_publisher_t imu_pub;

extern sensor_msgs__msg__LaserScan tof_msg;
extern geometry_msgs__msg__Twist cmd_vel_msg;
extern nav_msgs__msg__Odometry odom_msg;
extern sensor_msgs__msg__Imu imu_msg;

extern SemaphoreHandle_t ros_mutex;

void create_tasks()
{
    // Create four independent FreeRTOS tasks

    xTaskCreatePinnedToCore(
        tof_task, "TOF_Task",
        8192, NULL, 1, NULL, 1
    );

    xTaskCreatePinnedToCore(
        cmd_vel_task, "CMD_VEL_Task",
        8192, NULL, 1, NULL, 1
    );

    xTaskCreatePinnedToCore(
        odom_task, "ODOM_Task",
        8192, NULL, 1, NULL, 1
    );

    xTaskCreatePinnedToCore(
        imu_task, "IMU_Task",
        8192, NULL, 1, NULL, 1
    );
}

// Task 1: TOF LaserScan publisher
void tof_task(void *parameter)
{
    TickType_t last_wake = xTaskGetTickCount();

    VL53L0X tof;
    
    Wire1.begin(I2C_SDA, I2C_SCL);
    
    tof.setBus(&Wire1);
    tof.setTimeout(500);
    if(!tof.init())
        Serial.println("Time of flight sensor not detected!");
    else
        Serial.println("ToF connected!");

    while (1)
    {
        update_stamp(&tof_msg.header.stamp);

        // Dummy distance measurements (meters)
        tof_msg.ranges.data[0] = 1.0f;
        tof_msg.ranges.data[1] = 1.2f;
        tof_msg.ranges.data[2] = 1.5f;
        tof_msg.ranges.data[3] = 1.2f;
        tof_msg.ranges.data[4] = 1.0f;

        xSemaphoreTake(ros_mutex, portMAX_DELAY);
        rcl_publish(&tof_pub, &tof_msg, NULL);
        xSemaphoreGive(ros_mutex);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(100));
    }
}

// Task 2: CMD_VEL motor setup
void cmd_vel_task(void *parameter)
{
    TickType_t last_wake = xTaskGetTickCount();

    HiwonderMotorDriver motors;

    if (!motors.begin(DRIVER_I2C_SDA, DRIVER_I2C_SCL))
        Serial.println("Motor driver not detected!");
    else
        Serial.println("Driver connected!");
    motors.setMotorType(HiwonderMotorDriver::N20_MOTOR);
    motors.stopAll();

    while (1)
    {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(100));
    }
}

// Task 3: ODOM publisher
void odom_task(void *parameter)
{
    TickType_t last_wake = xTaskGetTickCount();

    float x = 0.0f;
    float yaw = 0.0f;

    while (1)
    {
        float dt = 0.05f;

        // Simulated movement
        float linear_velocity = 0.3f;
        float angular_velocity = 0.1f;

        x += linear_velocity * dt;
        yaw += angular_velocity * dt;

        update_stamp(&odom_msg.header.stamp);

        // Position
        odom_msg.pose.pose.position.x = x;
        odom_msg.pose.pose.position.y = 0.0;
        odom_msg.pose.pose.position.z = 0.0;

        // Orientation quaternion (rotation around Z)
        odom_msg.pose.pose.orientation.x = 0.0;
        odom_msg.pose.pose.orientation.y = 0.0;
        odom_msg.pose.pose.orientation.z = sinf(yaw / 2.0f);
        odom_msg.pose.pose.orientation.w = cosf(yaw / 2.0f);

        // Linear velocity
        odom_msg.twist.twist.linear.x = linear_velocity;
        odom_msg.twist.twist.linear.y = 0.0;
        odom_msg.twist.twist.linear.z = 0.0;

        // Angular velocity
        odom_msg.twist.twist.angular.x = 0.0;
        odom_msg.twist.twist.angular.y = 0.0;
        odom_msg.twist.twist.angular.z = angular_velocity;

        xSemaphoreTake(ros_mutex, portMAX_DELAY);
        rcl_publish(&odom_pub, &odom_msg, NULL);
        xSemaphoreGive(ros_mutex);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(50));
    }
}

// Task 4: IMU publisher
void imu_task(void *parameter)
{
    TickType_t last_wake = xTaskGetTickCount();

    while (1)
    {
        update_stamp(&imu_msg.header.stamp);

        // Orientation quaternion
        imu_msg.orientation.x = 0.0;
        imu_msg.orientation.y = 0.0;
        imu_msg.orientation.z = 0.0;
        imu_msg.orientation.w = 1.0;

        // Angular velocity (rad/s)
        imu_msg.angular_velocity.x = 0.0;
        imu_msg.angular_velocity.y = 0.0;
        imu_msg.angular_velocity.z = 0.1;

        // Linear acceleration (m/s^2)
        imu_msg.linear_acceleration.x = 0.0;
        imu_msg.linear_acceleration.y = 0.0;
        imu_msg.linear_acceleration.z = 9.81;

        xSemaphoreTake(ros_mutex, portMAX_DELAY);
        rcl_publish(&imu_pub, &imu_msg, NULL);
        xSemaphoreGive(ros_mutex);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(20));
    }
}
