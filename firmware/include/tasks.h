#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include "microros.h"
#include "VL53L0X.h"
#include "HiwonderMotorDriver.h"
#include <Adafruit_MPU6050.h>

void create_tasks();
void tof_task(void *parameter);
void wheel_cmd_task(void *parameter);
void wheel_angles_task(void *parameter);
void imu_task(void *parameter);