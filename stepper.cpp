#include "header.h"

//RMT finish cb
extern "C" bool IRAM_ATTR rmt_tx_done_cb(rmt_channel_handle_t tx_chan, const rmt_tx_done_event_data_t *edata, void *user_ctx)
{
    BaseType_t high_task_wakeup=pdFALSE;
    xTaskNotifyIndexedFromISR(task_STEP_handle, 0, STP_NTCODE_MOVE_FINISHED, eSetValueWithoutOverwrite, &high_task_wakeup);
    return high_task_wakeup==pdTRUE;
}

rmt_channel_handle_t rmt_tx=NULL;
rmt_tx_channel_config_t rmt_cfg={};
rmt_encoder_handle_t copy_encoder=NULL;
rmt_copy_encoder_config_t copy_encoder_config={};

//one step template
rmt_symbol_word_t single_step={
    .duration0=1,
    .level0=1,
    .duration1=1,
    .level1=0,
};

osc_profile_t global_osc_profile;
stepper_t *stepper;

void task_stepper(void *args)
{
    uint32_t ntcode=0xffff;
    while(true)
    {
        xTaskNotifyWaitIndexed(0, 0x00, 0xff, &ntcode, portMAX_DELAY);
        xSemaphoreTake(stepper->get_mutex(), portMAX_DELAY);
        switch(ntcode)
        {
        case STP_NTCODE_MOVE_FINISHED:
            if(stepper->get_state()==OSCILATING)
            {
                stepper->continue_osc();
                
            }
            else 
            {
                if(stepper->get_state()==stepper_state_t::PICKING_UP)
                {
                    stepper->set_safe_to_osc(true);
                    stepper->set_state(stepper_state_t::IDLE);
                }
                else 
                {
                    if(stepper->get_state()==stepper_state_t::PUTTING_BACK)
                    {
                        stepper->set_safe_to_osc(false);
                        stepper->set_state(stepper_state_t::PARKED);
                    }
                    else stepper->set_state(stepper_state_t::IDLE);
                }
            }
            break;

        case STP_NTCODE_START_OSC:
            stepper->start_oscillations();
            
            break;

        case STP_NTCODE_STOP_OSC:
            stepper->stop_oscillations();
            break;
            
        case STP_NTCODE_UPDATE_OSC:
            stepper->schedule_update_osc();
        
            break;
            
        case STP_NTCODE_MOVE_TO_OSC:
            stepper->move_to_osc_from_start();
            break;
            
        case STP_NTCODE_MOVE_TO_START:
            stepper->move_to_start_from_osc();
            break;
            
        case STP_NTCODE_ENABLE:
            //ESP_LOGI("STEP", "set enabled");
            stepper->set_enabled(true);
            break;
            
        case STP_NTCODE_DISABLE:
            //ESP_LOGI("STEP", "set disabled");
            stepper->set_enabled(false);
            break;

        case STP_NTCODE_DEBUG:
            //ESP_LOGI("STEP", "debug: move");
            stepper->move(10.0f, DIR_FORWARD, 1000);
            break;
            
        
        default:
            break;
        }
        xSemaphoreGive(stepper->get_mutex());
    }
}
void stepper_t::debug()
{
    state=stepper_state_t::MOVE_TO_POINT;
    set_enabled(true);
    direction_t dir=DIR_FORWARD;
    while(true)
    {
        vTaskDelay(pdMS_TO_TICKS(2000));
        move(10.0f, dir, 1000);
        if(dir==DIR_FORWARD) dir=DIR_BACKWARD;
        else dir=DIR_FORWARD;
    }
}

void stepper_init()
{
    //gpio setup
    gpio_config_t out_gpio_conf={
        .pin_bit_mask=
        (1ULL<<DIR_GPIO)    |
        (1ULL<<TMC_EN_GPIO),
        .mode=GPIO_MODE_OUTPUT,             
        .pull_up_en=GPIO_PULLUP_DISABLE,    
        .pull_down_en=GPIO_PULLDOWN_DISABLE,
        .intr_type=GPIO_INTR_DISABLE        
    };
    ESP_ERROR_CHECK(gpio_config(&out_gpio_conf));
    ESP_ERROR_CHECK(gpio_set_level(TMC_EN_GPIO, !TMC_ENABLED_LVL));
    ESP_ERROR_CHECK(gpio_set_level(DIR_GPIO, 0));


    //rmt channel config
    rmt_cfg.gpio_num=STEP_GPIO;
    rmt_cfg.clk_src=RMT_CLK_SRC_DEFAULT;
    rmt_cfg.resolution_hz=1000000;
    rmt_cfg.mem_block_symbols=64; //how many unique step templates (64minimum)
    rmt_cfg.trans_queue_depth=10;  //how many unique step sequance calls

    ESP_ERROR_CHECK(rmt_new_tx_channel(&rmt_cfg, &rmt_tx));

    ESP_ERROR_CHECK(rmt_new_copy_encoder(&copy_encoder_config, &copy_encoder));

    rmt_tx_event_callbacks_t cbs={
        .on_trans_done=rmt_tx_done_cb,
    };
    ESP_ERROR_CHECK(rmt_tx_register_event_callbacks(rmt_tx, &cbs, NULL));
    ESP_ERROR_CHECK(rmt_enable(rmt_tx));

    if(STP_OSC_MAX_AMPL_MM<STP_OSC_DEF_AMPL_MM) global_osc_profile.amplitude=STP_OSC_MAX_AMPL_MM;
    else global_osc_profile.amplitude=STP_OSC_DEF_AMPL_MM;
    global_osc_profile.frequency=STP_OSC_DEF_FREQ_HZ;

    global_osc_profile.scheduled_update=false;
    global_osc_profile.stop_cond=false;

    global_osc_profile.step_time_us=2;
    global_osc_profile.current_dir=DIR_BACKWARD;
    global_osc_profile.mutex=xSemaphoreCreateMutex();

    /*stepper_t class instace*/    
    stepper=new stepper_t(&global_osc_profile, enc_dev);
    if(stepper==nullptr)
    {
        ESP_LOGE("STP", "stepper_t creation error");
        exit(-1);
    }
}

/*stepper class*/

stepper_t::stepper_t(osc_profile_t *_osc_profile, i2c_dev_t* _enc)
    :osc_profile(_osc_profile), enc(_enc)
{
    state=stepper_state_t::PARKED;
    osc_start_pos_enc=0;
    safe_to_osc=false;
    mutex=xSemaphoreCreateMutex();//fuck tests

    set_enabled(false);

    tmc_driver=new tmc22_t(TMC_ADDR, TMC_PORT, TMC_RX_GPIO, TMC_TX_GPIO);
    if(tmc_driver==nullptr) CRIT_ERROR("TMC", "instance creation error");
    
    ESP_ERROR_CHECK(tmc_driver->configure());
}

void stepper_t::start_oscillations()
{
    if(state!=stepper_state_t::IDLE) return;
    state=OSCILATING;

    as56_get_raw_angle(enc, &osc_start_pos_enc);
    //ESP_LOGI("STP", "start %d", osc_start_pos_enc);

    xSemaphoreTake(osc_profile->mutex, portMAX_DELAY);
    osc_profile->current_dir=DIR_BACKWARD;//at start "the last" move was backward;
    update_oscillations();
    xSemaphoreGive(osc_profile->mutex);

    continue_osc();
}

void stepper_t::stop_oscillations()
{
    if(state!=stepper_state_t::OSCILATING) return;

    xSemaphoreTake(osc_profile->mutex, portMAX_DELAY);
    osc_profile->stop_cond=true;
    xSemaphoreGive(osc_profile->mutex);
}

void stepper_t::continue_osc()
{
    xSemaphoreTake(osc_profile->mutex, portMAX_DELAY);
    if(osc_profile->current_dir==DIR_FORWARD)
    {//midway point
        set_direction(DIR_BACKWARD);
        osc_profile->current_dir=DIR_BACKWARD;
    }
    else
    {//beggining of the period
        if(osc_profile->stop_cond==true)
        {
            state=IDLE;
            osc_profile->stop_cond=false;
            xSemaphoreGive(osc_profile->mutex);
            return;
        }
        set_direction(DIR_FORWARD);
        osc_profile->current_dir=DIR_FORWARD;

        uint16_t cur_enc_pos;
        as56_get_raw_angle(enc, &cur_enc_pos);
        if(cur_enc_pos!=0xFFFF)//encoder ERROR value
        {
            int16_t raw_delta=(int16_t)(cur_enc_pos-osc_start_pos_enc);
            if(raw_delta>2048)  raw_delta-=4096;
            if(raw_delta<-2048) raw_delta+=4096;
            osc_delta_start_pos_enc=raw_delta;
        }

        if(osc_profile->scheduled_update==true)
        {
            osc_profile->scheduled_update=false;
            update_oscillations();
        }
    }
    rmt_transmit_config_t rmt_tx_cfg={};
    
    if(abs(osc_delta_start_pos_enc)>STP_OSC_DELTA_START_ENC_THR && osc_profile->current_dir==DIR_FORWARD)
    {//correction for outbound move
        int32_t compensated_steps=(int32_t)osc_profile->total_steps - osc_delta_start_pos_enc/STP_ENC_PER_USTEP;
        if(compensated_steps<1) compensated_steps=1;
        rmt_tx_cfg.loop_count=(uint32_t)compensated_steps;
    }
    else rmt_tx_cfg.loop_count=osc_profile->total_steps;

    single_step.duration0=osc_profile->step_time_us/2;
    single_step.duration1=osc_profile->step_time_us-single_step.duration0;

    xSemaphoreGive(osc_profile->mutex);
    ESP_ERROR_CHECK(rmt_transmit(rmt_tx, copy_encoder, &single_step, sizeof(single_step), &rmt_tx_cfg));
}

void stepper_t::update_oscillations()
{
    osc_profile->total_steps=distance_to_uSteps(osc_profile->amplitude);
    uint32_t steps_per_period=osc_profile->total_steps*2;
    osc_profile->step_time_us=frequency_to_step_time_us(osc_profile->frequency, steps_per_period);
}

void stepper_t::schedule_update_osc()
{
    osc_profile->scheduled_update=true;
}
            

void stepper_t::move(float distance, direction_t direction, uint16_t step_time_us)
{
    if(state==stepper_state_t::IDLE || state==stepper_state_t::PARKED) return; //reject commands

    uint32_t total_steps=distance_to_uSteps(distance);

    if(step_time_us<2) step_time_us=2;//minimum possible step duration
    single_step.duration0=step_time_us/2;
    single_step.duration1=step_time_us-single_step.duration0;

    rmt_transmit_config_t rmt_tx_cfg={};
    rmt_tx_cfg.loop_count=total_steps;

    set_direction(direction);

    ESP_ERROR_CHECK(rmt_transmit(rmt_tx, copy_encoder, &single_step, sizeof(single_step), &rmt_tx_cfg));
}

void stepper_t::move_to_osc_from_start()
{
    if(state!=stepper_state_t::PARKED) return;//reject if not at start position
    state=stepper_state_t::PICKING_UP;

    as56_get_raw_angle(enc, &absolute_start_pos_enc);
    move(TABLE_START_MARGIN_MM, direction_t::DIR_FORWARD, STP_PICKUP_STEP_TIME_US);
}

void stepper_t::move_to_start_from_osc()
{
    if(state!=stepper_state_t::IDLE) return;
    state=stepper_state_t::PUTTING_BACK;
    safe_to_osc=false;

    uint16_t cur_pos_enc;
    as56_get_raw_angle(enc, &cur_pos_enc);
    move(
        enc_pos_to_distance(cur_pos_enc, absolute_start_pos_enc)-0.25f,
        direction_t::DIR_BACKWARD,
        STP_PUTBACK_STEP_TIME_US
    );
}

float stepper_t::enc_pos_to_distance(uint16_t start_enc, uint16_t stop_enc)
{
    int32_t delta_enc=(int32_t)stop_enc-(int32_t)start_enc;
    if(delta_enc>2048) delta_enc-=4096;
    else if(delta_enc<-2048) delta_enc+=4096;
    float distance_mm=((float)delta_enc/4096.0f*PINION_CIRC);
    return (distance_mm<0.0f) ? -distance_mm : distance_mm;
}

void stepper_t::set_enabled(bool _enabled)
{
    enabled=_enabled;
    if(enabled) gpio_set_level(TMC_EN_GPIO, TMC_ENABLED_LVL);
    else        gpio_set_level(TMC_EN_GPIO, !TMC_ENABLED_LVL);
}

void stepper_t::set_direction(direction_t direction)
{
    if(direction==DIR_FORWARD) gpio_set_level(DIR_GPIO, 0);
    else gpio_set_level(DIR_GPIO, 1);

    esp_rom_delay_us(1);//safety
}

uint32_t stepper_t::distance_to_uSteps(float distance_mm)
{
    float steps=(distance_mm*FULLSTEPS_PER_ROT*USTEP_MULT)/PINION_CIRC;
    return (uint32_t)(steps + 0.5f);
}

uint16_t stepper_t::frequency_to_step_time_us(float frequency_hz, uint32_t steps_per_period)
{
    uint16_t step_time_us=0;
    if(frequency_hz>0.0f && steps_per_period>0)
    {
        float step_time_us_float=1000000.0f/(frequency_hz*(float)steps_per_period);
        step_time_us=(uint16_t)(step_time_us_float+0.5f);
        
    }
    if(step_time_us<2) step_time_us=2;
    return step_time_us;
}



