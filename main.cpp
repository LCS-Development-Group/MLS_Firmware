#include "header.h"

TaskHandle_t task_STEP_handle;
TaskHandle_t task_INT_handle;

extern "C" void app_main(void)
{
    // setup();
    // ESP_ERROR_CHECK(rmt_enable(rmt_tx));
    ESP_ERROR_CHECK(i2cdev_init());

    //encoder_init();
    //stepper_init();
    //interface_init();

    tmc_init();
    uint32_t data=0x01;
    ESP_LOGW("Main","%s", esp_err_to_name(tmc_stepper->read_register(0x06, &data)));
    ESP_LOGW("Main", "data: %x", data);

    vTaskDelay(portMAX_DELAY);
    
    // //temp test
    // uint16_t angle;
    // esp_err_t err;
    // while(true)
    // {
    //     angle=as56_get_raw_angle(&enc_dev);
    //     ESP_LOGI("ENC", "%d", angle);

    //     vTaskDelay(pdMS_TO_TICKS(250));
    // }

    if(xTaskCreate(task_stepper, "step", 8192, NULL, 1, &task_STEP_handle)!=pdPASS)
    {
        ESP_LOGE("MAIN", "task_stepper creation error");
        return;
    }

    if(xTaskCreate(task_interface, "IC", 2048, NULL, 1, &task_INT_handle)!=pdPASS)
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
