#include "header.h"
#include <math.h>

TaskHandle_t task_STP_handle;
TaskHandle_t task_COM_handle;
TaskHandle_t task_LOG_handle;

QueueHandle_t task_STP_queue;
QueueHandle_t task_COM_queue;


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

    task_STP_queue=xQueueCreate(STP::QSIZE, sizeof(uint8_t));
    configASSERT(task_STP_queue!=NULL);

    task_COM_queue=xQueueCreate(COM::QSIZE, sizeof(uint8_t));
    configASSERT(task_COM_queue!=NULL);

    encoder_init();
    stepper_init();
    com_init();

    #if DEBUG_GATHER_ENC_DATA
    log_queue=xQueueCreate(32, sizeof(int32_t));
    if(xTaskCreate(task_log, "LG", 4096, NULL, 1, &task_LOG_handle)!=pdPASS)
        CRIT_ERROR("MAIN", "task_logger creation error");
    #endif
    
    configASSERT(xTaskCreate(task_stp_main, "STP", 8192, NULL, 1, &task_STP_handle)==pdPASS);
    configASSERT(xTaskCreate(task_com_main, "COM", 8192, NULL, 2, &task_COM_handle)==pdPASS);

    #if DEBUG_TMC_SG_MONITOR
    uint16_t sg_val=0;
    uint32_t tstep_val=0;
    while(true)
    {
        xSemaphoreTake(stepper->get_mutex(), portMAX_DELAY);
        if(stepper->get_state()==STP::stepper_state_t::CALIBRATION)
        {
            if(stepper->debug_poll_calib(&sg_val, &tstep_val)==ESP_OK)
                ESP_LOGI("SG_MON", "SG=%u TSTEP=%lu dist=%.2f", sg_val, tstep_val, fabsf(stepper->get_current_pos_mm()));
        }
        xSemaphoreGive(stepper->get_mutex());
        vTaskDelay(pdMS_TO_TICKS(30));
    }
    #endif
}