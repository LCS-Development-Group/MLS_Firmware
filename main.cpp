#include "header.h"

TaskHandle_t task_STEP_handle;
TaskHandle_t task_INT_handle;
TaskHandle_t task_LOG_handle;


#if DEBUG_GATHER_ENC_DATA
QueueHandle_t log_queue;
void task_log(void *args)
{
    uint16_t samples[2];
    bool idx=0;
    while(true)
    {
        xQueueReceive(log_queue, &samples[idx], portMAX_DELAY);
        if(idx==1)printf("#%d;%d\n", samples[0], samples[1]);
        idx=!idx;
    }
}
#endif

extern "C" void app_main(void)
{
    ESP_ERROR_CHECK(i2cdev_init());

    encoder_init();
    stepper_init();
    interface_init();

    

    #if DEBUG_GATHER_ENC_DATA
    log_queue=xQueueCreate(32, sizeof(int32_t));
    if(xTaskCreate(task_log, "LG", 4096, NULL, 1, &task_LOG_handle)!=pdPASS)
        CRIT_ERROR("MAIN", "task_logger creation error");
    #endif

    if(xTaskCreate(task_stepper, "STP", 8192, NULL, 1, &task_STEP_handle)!=pdPASS)
        CRIT_ERROR("MAIN", "task_stepper creation error");

    if(xTaskCreate(task_interface, "IC", 4096, NULL, 1, &task_INT_handle)!=pdPASS)
        CRIT_ERROR("MAIN", "task_interface creation error");

}