// #include <Arduino.h>
// #include "HiwonderMotorDriver.h"
// #include "VL53L0X.h"

// #define DRIVER_I2C_SDA 26
// #define DRIVER_I2C_SCL 25

// #define I2C_SDA 22
// #define I2C_SCL 21

// HiwonderMotorDriver motors;
// VL53L0X tof;

// void setup() {
//     Serial.begin(115200);
    
//     Wire1.begin(I2C_SDA, I2C_SCL);
    
//     tof.setBus(&Wire1);
//     tof.setTimeout(500);
//     if(!tof.init())
//         Serial.println("Time of flight sensor not detected!");
//     else
//         Serial.println("ToF connected!");

//     if (!motors.begin(DRIVER_I2C_SDA, DRIVER_I2C_SCL))
//         Serial.println("Motor driver not detected!");
//     else
//         Serial.println("Driver connected!");
//     motors.setMotorType(HiwonderMotorDriver::N20_MOTOR);
//     motors.stopAll();
// }

// void loop() {
//     uint16_t d = tof.readRangeSingleMillimeters();
//     if (d < 50) motors.setAllMotorSpeeds(20, 20, 20, 20); else motors.stopAll();
//     Serial.println(d);
//     delay(200);
// }





#include <Arduino.h>

#include "microros.h"
#include "tasks.h"

extern rcl_allocator_t allocator;
extern rclc_support_t support;
extern rcl_node_t node;

extern rcl_publisher_t tof_pub;
extern rcl_publisher_t cmd_vel_pub;
extern rcl_publisher_t odom_pub;
extern rcl_publisher_t imu_pub;

extern sensor_msgs__msg__LaserScan tof_msg;
extern geometry_msgs__msg__Twist cmd_vel_msg;
extern nav_msgs__msg__Odometry odom_msg;
extern sensor_msgs__msg__Imu imu_msg;

extern SemaphoreHandle_t ros_mutex;

void setup()
{
    Serial.begin(115200);

    initialize_microros_node();
    initialize_publishers();
    initialize_messages();

    ros_mutex = xSemaphoreCreateMutex();

    if (ros_mutex == NULL) {
        error_loop();
    }

}

void loop()
{
    vTaskDelay(portMAX_DELAY);
}
