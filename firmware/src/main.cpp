#include "main.h"

extern SemaphoreHandle_t ros_mutex;

void setup()
{
    Serial.begin(115200);

    initialize_microros_node();
    initialize_messages();
    initialize_publishers();
    initialize_subscribers();

    ros_mutex = xSemaphoreCreateMutex();

    if (ros_mutex == NULL) {
        error_loop();
    }

    create_tasks();
}

void loop()
{
    spin_microros_executor();
    vTaskDelay(pdMS_TO_TICKS(10));
}
