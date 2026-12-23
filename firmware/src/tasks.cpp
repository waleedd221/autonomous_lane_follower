#include <tasks.h>
#include <math.h>

#define DRIVER_I2C_SDA 26
#define DRIVER_I2C_SCL 25

#define I2C_SDA 22
#define I2C_SCL 21

// Calibrate this to your exact N20 encoder counts per 1 full wheel revolution
// (e.g., 7 PPR * 4 quadrature * gear_ratio; 1:100 -> 2800.0f, 1:50 -> 1400.0f)
static constexpr float ENCODER_TICKS_PER_REV = 1500.0f;
static constexpr float TICKS_TO_RAD = (2.0f * static_cast<float>(M_PI)) / ENCODER_TICKS_PER_REV;
static constexpr float RAD_S_TO_TICKS_PER_10MS =
    (ENCODER_TICKS_PER_REV / (2.0f * static_cast<float>(M_PI))) * 0.01f;

static constexpr uint32_t CMD_TIMEOUT_MS = 500;
static constexpr int IMU_CALIB_SAMPLES = 200;

static constexpr float MAX_WHEEL_ACCEL = 6.0f;   // rad/s^2 (lower = gentler start/stop)
static constexpr float MAX_WHEEL_JERK  = 20.0f;  // rad/s^3 (rounds the corners of the ramp)
static constexpr float CTRL_DT         = 0.05f;  // 20 Hz loop period [s]

extern rcl_publisher_t tof_pub;
extern rcl_publisher_t wheel_angles_pub;
extern rcl_publisher_t imu_pub;

extern std_msgs__msg__Int32 tof_msg;
extern std_msgs__msg__Float32MultiArray wheel_angles_msg;
extern std_msgs__msg__Float32MultiArray imu_msg;

extern SemaphoreHandle_t ros_mutex;
extern SemaphoreHandle_t cmd_mutex;
extern void publish_diagnostic(const char * text);

uint16_t range_mm = 0;

SemaphoreHandle_t motor_i2c_mutex = NULL;
SemaphoreHandle_t sensor_i2c_mutex = NULL;
volatile bool motor_driver_ready = false;

HiwonderMotorDriver motors;
Adafruit_MPU6050 imu;

double wheel_velocity_setpoints[4] = {0.0, 0.0, 0.0, 0.0};
uint32_t last_wheel_cmd_ms = 0;

static int8_t rad_s_to_hiwonder_speed(double rad_s)
{
    if (!isfinite(rad_s)) {
        return 0;
    }
    long ticks = lround(rad_s * static_cast<double>(RAD_S_TO_TICKS_PER_10MS));
    if (ticks > 100) ticks = 100;
    if (ticks < -100) ticks = -100;
    return static_cast<int8_t>(ticks);
}

void create_tasks()
{
    motor_i2c_mutex = xSemaphoreCreateMutex();
    sensor_i2c_mutex = xSemaphoreCreateMutex();

    // Initialize shared sensor I2C bus once before starting tasks
    Wire1.begin(I2C_SDA, I2C_SCL);

    xTaskCreatePinnedToCore(tof_task,          "TOF_Task",          8192, NULL, 1, NULL, 1);
    xTaskCreatePinnedToCore(wheel_cmd_task,    "WHEEL_CMD_Task",    8192, NULL, 2, NULL, 1);
    xTaskCreatePinnedToCore(wheel_angles_task, "WHEEL_ANGLES_Task", 8192, NULL, 1, NULL, 1);
    xTaskCreatePinnedToCore(imu_task,          "IMU_Task",          8192, NULL, 2, NULL, 1);
}

// Task 1: ToF raw-data publisher (/tof/raw, mm)
void tof_task(void *parameter)
{
    VL53L0X tof;
    tof.setBus(&Wire1);
    tof.setTimeout(500);
    tof.setSignalRateLimit(0.1);
    tof.setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 18);
    tof.setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 14);

    while (true) {
        xSemaphoreTake(sensor_i2c_mutex, portMAX_DELAY);
        bool ok = tof.init();
        tof.setBus(&Wire1);
        if (ok) {
            tof.setTimeout(500);
            tof.setSignalRateLimit(0.1);
            tof.setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 18);
            tof.setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 14);
            tof.startContinuous(100);
            tof.setMeasurementTimingBudget(66000);
        }
        xSemaphoreGive(sensor_i2c_mutex);

        if (ok) {
            break;
        }
        publish_diagnostic("ToF not detected");
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    publish_diagnostic("ToF connected");

    TickType_t last_wake = xTaskGetTickCount();
    while (1) {
        Wire1.setTimeOut(20); // prevent long I2C stalls
        xSemaphoreTake(sensor_i2c_mutex, portMAX_DELAY);
        uint16_t buffer = tof.readRangeContinuousMillimeters();
        bool timed_out = tof.timeoutOccurred();
        xSemaphoreGive(sensor_i2c_mutex);

        static uint8_t outOfRange_counter = 0;
        static uint8_t inRange_counter = 0;
        if (!timed_out)
        {
            if (buffer < 2000) { // Normal reading
                outOfRange_counter = 0;
                if (inRange_counter < 2) inRange_counter++;
                if (inRange_counter >= 2) range_mm = buffer;
            } else { // Out of range reading
                inRange_counter = 0;
                if (outOfRange_counter >= 1) { 
                    range_mm = buffer;
                } else {
                    outOfRange_counter++;
                }
            }
        }

        // Pi TofBridgeNode maps <= 0 or out-of-range (>2000mm) to math.inf
        tof_msg.data = timed_out ? -1 : static_cast<int32_t>(range_mm);

        xSemaphoreTake(ros_mutex, portMAX_DELAY);
        (void)rcl_publish(&tof_pub, &tof_msg, NULL);
        xSemaphoreGive(ros_mutex);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(100));
    }
}

// Task 2: Motor driver init, S-curve velocity ramping (20 Hz), and safety watchdog
void wheel_cmd_task(void *parameter)
{
    while (true) {
        xSemaphoreTake(motor_i2c_mutex, portMAX_DELAY);
        bool ok = motors.begin(DRIVER_I2C_SDA, DRIVER_I2C_SCL, 50000);
        if (ok) {
            Wire.setTimeOut(20); // prevent long I2C stalls
            motors.setMotorType(HiwonderMotorDriver::N20_MOTOR);
            motors.stopAll();
        }
        xSemaphoreGive(motor_i2c_mutex);

        if (ok) {
            break;
        }
        publish_diagnostic("Motor driver not detected");
        vTaskDelay(pdMS_TO_TICKS(200));
    }

    motor_driver_ready = true;
    publish_diagnostic("Motor driver connected");

    float cur_vel[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float cur_acc[4] = {0.0f, 0.0f, 0.0f, 0.0f};

    TickType_t last_wake = xTaskGetTickCount();
    while (1) {
        float target[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        uint32_t last_ms = 0;

        if (xSemaphoreTake(cmd_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            for (int i = 0; i < 4; i++) {
                target[i] = static_cast<float>(wheel_velocity_setpoints[i]);
            }
            last_ms = last_wheel_cmd_ms;
            xSemaphoreGive(cmd_mutex);
        }

        // Watchdog: ramp smoothly down to 0 if commands stop arriving
        bool timed_out = (last_ms == 0) || ((millis() - last_ms) > CMD_TIMEOUT_MS);
        if (timed_out) {
            for (int i = 0; i < 4; i++) {
                target[i] = 0.0f;
            }
        }

        // True jerk-limited S-curve per wheel
        for (int i = 0; i < 4; i++) {
            if (!isfinite(target[i])) {
                target[i] = 0.0f;
            }
            float err = target[i] - cur_vel[i];
            float desired_acc = err * 6.0f;
            float max_a_brake = sqrtf(2.0f * MAX_WHEEL_JERK * fabsf(err));
            float a_lim = fminf(MAX_WHEEL_ACCEL, max_a_brake);

            if (desired_acc > a_lim) desired_acc = a_lim;
            if (desired_acc < -a_lim) desired_acc = -a_lim;

            float da = desired_acc - cur_acc[i];
            float max_da = MAX_WHEEL_JERK * CTRL_DT;
            if (da > max_da) da = max_da;
            if (da < -max_da) da = -max_da;
            cur_acc[i] += da;

            cur_vel[i] += cur_acc[i] * CTRL_DT;

            // Prevent overshoot & snap cleanly to zero at rest
            if ((err > 0.0f && cur_vel[i] > target[i]) ||
                (err < 0.0f && cur_vel[i] < target[i])) {
                cur_vel[i] = target[i];
                cur_acc[i] = 0.0f;
            }
            if (fabsf(target[i]) < 0.01f && fabsf(cur_vel[i]) < 0.05f) {
                cur_vel[i] = 0.0f;
                cur_acc[i] = 0.0f;
            }
        }

        int8_t s0 = rad_s_to_hiwonder_speed(cur_vel[0]);
        int8_t s1 = rad_s_to_hiwonder_speed(cur_vel[1]);
        int8_t s2 = rad_s_to_hiwonder_speed(cur_vel[2]);
        int8_t s3 = rad_s_to_hiwonder_speed(cur_vel[3]);

        xSemaphoreTake(motor_i2c_mutex, portMAX_DELAY);
        if (s0 == 0 && s1 == 0 && s2 == 0 && s3 == 0) {
            motors.stopAll();
        } else {
            motors.setAllMotorSpeeds(s0, s1, s2, s3);
        }
        xSemaphoreGive(motor_i2c_mutex);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(50)); // 20 Hz
    }
}

// Task 3: Wheel encoder angle publisher (/wheel_angles_raw, [FL, RL, FR, RR] in rad)
void wheel_angles_task(void *parameter)
{
    while (!motor_driver_ready) {
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    TickType_t last_wake = xTaskGetTickCount();
    while (1) {
        int32_t encoders[4];

        xSemaphoreTake(motor_i2c_mutex, portMAX_DELAY);
        bool ok = motors.readEncoders(encoders);
        for (int r = 0; !ok && r < 2; r++) {
            delay(2);
            ok = motors.readEncoders(encoders);
        }
        xSemaphoreGive(motor_i2c_mutex);

        if (ok) {
            // Map motor channels [M1=FL, M2=FR, M3=RL, M4=RR] -> Pi order [FL, RL, FR, RR] in rad
            wheel_angles_msg.data.data[0] = static_cast<float>(encoders[0]) * TICKS_TO_RAD; // FL
            wheel_angles_msg.data.data[1] = static_cast<float>(encoders[2]) * TICKS_TO_RAD; // RL
            wheel_angles_msg.data.data[2] = static_cast<float>(encoders[1]) * TICKS_TO_RAD; // FR
            wheel_angles_msg.data.data[3] = static_cast<float>(encoders[3]) * TICKS_TO_RAD; // RR

            xSemaphoreTake(ros_mutex, portMAX_DELAY);
            (void)rcl_publish(&wheel_angles_pub, &wheel_angles_msg, NULL);
            xSemaphoreGive(ros_mutex);
        } else {
            publish_diagnostic("Failed to read wheel encoders");
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(50)); // 20 Hz
    }
}

// Task 4: IMU publisher (/imu/raw, [ax, ay, az (m/s^2), gx, gy, gz (rad/s)])
void imu_task(void *parameter)
{
    while (true) {
        xSemaphoreTake(sensor_i2c_mutex, portMAX_DELAY);
        Wire1.setTimeOut(20); // prevent long I2C stalls
        bool ok = imu.begin(0x68, &Wire1);
        if (ok) {
            imu.setAccelerometerRange(MPU6050_RANGE_8_G);
            imu.setGyroRange(MPU6050_RANGE_500_DEG);
            imu.setFilterBandwidth(MPU6050_BAND_44_HZ);
        }
        xSemaphoreGive(sensor_i2c_mutex);

        if (ok) {
            break;
        }
        publish_diagnostic("IMU not detected");
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    // Calibrate gyro bias while robot is stationary at boot
    float gx_bias = 0.0f, gy_bias = 0.0f, gz_bias = 0.0f;
    for (int i = 0; i < IMU_CALIB_SAMPLES; i++) {
        sensors_event_t acc, rot, t;
        xSemaphoreTake(sensor_i2c_mutex, portMAX_DELAY);
        imu.getEvent(&acc, &rot, &t);
        xSemaphoreGive(sensor_i2c_mutex);

        gx_bias += rot.gyro.x;
        gy_bias += rot.gyro.y;
        gz_bias += rot.gyro.z;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    gx_bias /= IMU_CALIB_SAMPLES;
    gy_bias /= IMU_CALIB_SAMPLES;
    gz_bias /= IMU_CALIB_SAMPLES;
    publish_diagnostic("IMU connected and calibrated");

    TickType_t last_wake = xTaskGetTickCount();
    while (1) {
        sensors_event_t acc, rot, t;
        xSemaphoreTake(sensor_i2c_mutex, portMAX_DELAY);
        imu.getEvent(&acc, &rot, &t);
        xSemaphoreGive(sensor_i2c_mutex);

        imu_msg.data.data[0] = acc.acceleration.x;
        imu_msg.data.data[1] = acc.acceleration.y;
        imu_msg.data.data[2] = acc.acceleration.z;
        imu_msg.data.data[3] = rot.gyro.x - gx_bias;
        imu_msg.data.data[4] = rot.gyro.y - gy_bias;
        imu_msg.data.data[5] = rot.gyro.z - gz_bias;

        xSemaphoreTake(ros_mutex, portMAX_DELAY);
        (void)rcl_publish(&imu_pub, &imu_msg, NULL);
        xSemaphoreGive(ros_mutex);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(20)); // 50 Hz
    }
}