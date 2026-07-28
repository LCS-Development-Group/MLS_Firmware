#include "header.h"

TaskHandle_t task_STEP_handle;
TaskHandle_t task_INT_handle;
TaskHandle_t task_LOG_handle;

QueueHandle_t log_queue;
void task_log(void *args)
{
    uint16_t samples[3];
    uint8_t idx=0;
    while(true)
    {
        xQueueReceive(log_queue, &samples[idx], portMAX_DELAY);
        if(idx==2)printf("%u,%u,%u\n", samples[0], samples[1], samples[2]);
        idx=(idx+1)%3;
    }
}

extern "C" void app_main(void)
{
    ESP_ERROR_CHECK(i2cdev_init());

    encoder_init();
    stepper_init();
    interface_init();

    log_queue=xQueueCreate(32, sizeof(uint16_t));

    if(xTaskCreate(task_log, "LG", 4096, NULL, 1, &task_LOG_handle)!=pdPASS)
    {
        ESP_LOGE("MAIN", "task_logger creation error");
        return;
    }

    if(xTaskCreate(task_stepper, "step", 8192, NULL, 1, &task_STEP_handle)!=pdPASS)
    {
        ESP_LOGE("MAIN", "task_stepper creation error");
        return;
    }

    if(xTaskCreate(task_interface, "IC", 4096, NULL, 1, &task_INT_handle)!=pdPASS)
    {
        ESP_LOGE("MAIN", "task_interface creation error");
        return;
    }
}