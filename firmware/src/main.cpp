#include "main.h"

extern SemaphoreHandle_t ros_mutex;
extern SemaphoreHandle_t cmd_mutex;

void setup()
{
    Serial.begin(115200);

    ros_mutex = xSemaphoreCreateMutex();
    cmd_mutex = xSemaphoreCreateMutex();
    if (ros_mutex == NULL || cmd_mutex == NULL) {
        error_loop();
    }

    initialize_microros_node();
    initialize_messages();
    initialize_publishers();
    initialize_subscribers();

    create_tasks();
}

void loop()
{
    spin_microros_executor();
    vTaskDelay(pdMS_TO_TICKS(10));
}