#include "header.h"

TaskHandle_t task_STEP_handle;
TaskHandle_t task_INT_handle;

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
    // setup();
    // ESP_ERROR_CHECK(rmt_enable(rmt_tx));
    ESP_ERROR_CHECK(i2cdev_init());

    encoder_init();
    stepper_init();
    interface_init();

    log_queue=xQueueCreate(32, sizeof(uint16_t));

    if(xTaskCreate(task_log, "LG", 4096, NULL, 1, &task_INT_handle)!=pdPASS)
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

    


    
    // vTaskDelay(pdMS_TO_TICKS(4000));
    // ESP_LOGI("RMT", "Moving to the center");
    // simple_move(1, 10, 1000);
    // vTaskDelay(pdMS_TO_TICKS(2000));


    // float amplitude=7.5, freq=7.5;
    // ESP_LOGI("RMT", "Oscilating at f=%0.1f Hz, A=%0.1f mm", freq, amplitude);

    // oscilate(freq, amplitude);

    // vTaskDelay(portMAX_DELAY);
}





/*
pinion diameter = 15mm
pinion circumference = ~47.123mm - linear motion after full rotation

s=12,5mm ->
    fullsteps=200*12,5/47.123
    steps=fullsteps*uSTEP_MULT
*/
