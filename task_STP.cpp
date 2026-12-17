#include "header.h"
#include <math.h>

//RMT finish cb
extern "C" bool IRAM_ATTR rmt_tx_done_cb(rmt_channel_handle_t tx_chan, const rmt_tx_done_event_data_t *edata, void *user_ctx)
{
    BaseType_t high_task_wakeup=pdFALSE;
    uint8_t sendval=STP::NTCODE::MOVE_FINISHED;
    xQueueSendFromISR(task_STP_queue, &sendval, &high_task_wakeup);
    return high_task_wakeup==pdTRUE;
}

//diag pin callback
extern "C" void IRAM_ATTR diag_isr_handler(void *args)
{
    gpio_intr_disable(TMC::GPIOS::DIAG);
    BaseType_t high_task_wakeup=pdFALSE;
    uint8_t sendval=STP::NTCODE::STALL_DETECT;
    xQueueSendToFrontFromISR(task_STP_queue, &sendval, &high_task_wakeup);
    if(high_task_wakeup==pdTRUE) portYIELD_FROM_ISR();
}

rmt_channel_handle_t rmt_tx=NULL;
rmt_tx_channel_config_t rmt_cfg={};
rmt_encoder_handle_t copy_encoder=NULL;
rmt_copy_encoder_config_t copy_encoder_config={};

stepper_t *stepper;

void task_stp_main(void *args)
{
    uint8_t ntcode=STP::NTCODE::NOP;
    while(true)
    {
        if(xQueueReceive(task_STP_queue, &ntcode, portMAX_DELAY)==pdPASS)
        {
            xSemaphoreTake(stepper->get_mutex(), portMAX_DELAY);
            switch(ntcode)
            {
            case STP::NTCODE::MOVE_FINISHED:
                stepper->move_finished_handler();
                break;

            case STP::NTCODE::EESTOP:
                stepper->eestop();
                break;

            case STP::NTCODE::ESTOP:
                stepper->estop();
                break;

            case STP::NTCODE::START_OSC:
                stepper->start_oscillations();
                break;

            case STP::NTCODE::STOP_OSC:
                stepper->stop_oscillations();
                break;
                
            case STP::NTCODE::PICK_UP:
                stepper->pick_up();
                break;
                
            case STP::NTCODE::PARK:
                stepper->park();
                break;

            case STP::NTCODE::START_PROCED:
                // stepper->start_procedure();
                ESP_LOGI("STP", "START_PROCED");
                break;

            case STP::NTCODE::STOP_PROCED:
                // stepper->stop_procedure();
                ESP_LOGI("STP", "STOP_PROCED");
                break;

            case STP::NTCODE::RESET:
                stepper->reset();
                break;
                
            case STP::NTCODE::ENABLE:
                stepper->enable();
                break;
                
            case STP::NTCODE::DISABLE:
                stepper->disable();
                break;

            case STP::NTCODE::DEBUG:
                // stepper->move(10.0f, DIR_FORWARD, 1000);
                break;

            case STP::NTCODE::STALL_DETECT:
                stepper->stall_detected_handler();
                break;
                
            default:
                break;
            }
            xSemaphoreGive(stepper->get_mutex());
        }
    }
}

void stepper_init()
{
    //gpio setup
    gpio_config_t out_gpio_conf={
        .pin_bit_mask=
        (1ULL<<TMC::GPIOS::DIR)    |
        (1ULL<<TMC::GPIOS::EN),
        .mode=GPIO_MODE_OUTPUT,             
        .pull_up_en=GPIO_PULLUP_DISABLE,    
        .pull_down_en=GPIO_PULLDOWN_DISABLE,
        .intr_type=GPIO_INTR_DISABLE        
    };
    ESP_ERROR_CHECK(gpio_config(&out_gpio_conf));
    ESP_ERROR_CHECK(gpio_set_level(TMC::GPIOS::EN, !TMC::GPIOS::ENABLED_LVL));
    ESP_ERROR_CHECK(gpio_set_level(TMC::GPIOS::DIR, 0));

    gpio_config_t in_gpio_conf={
        .pin_bit_mask=(1ULL<<TMC::GPIOS::DIAG),
        .mode=GPIO_MODE_INPUT,
        .pull_up_en=GPIO_PULLUP_DISABLE,
        .pull_down_en=GPIO_PULLDOWN_ENABLE,
        .intr_type=GPIO_INTR_HIGH_LEVEL
    };
    ESP_ERROR_CHECK(gpio_config(&in_gpio_conf));
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(TMC::GPIOS::DIAG, diag_isr_handler, NULL));
    ESP_ERROR_CHECK(gpio_intr_disable(TMC::GPIOS::DIAG));

    //rmt channel config
    rmt_cfg.gpio_num=TMC::GPIOS::STEP;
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

    /*stepper_t class instace*/    
    global_move_profile=new movement_profile_t(
        DYNAMIC_PARAM::DEF_FREQ_HZ,
        DYNAMIC_PARAM::DEF_AMPL_MM,
        DYNAMIC_PARAM::DEF_CNTR_MM,
        DYNAMIC_PARAM::DEF_LLIM_MM,
        DYNAMIC_PARAM::DEF_ULIM_MM
    );
    if(global_move_profile==nullptr) CRIT_ERROR("STEP", "move_profile creation error");

    stepper=new stepper_t(global_move_profile, enc_dev);
    if(stepper==nullptr) CRIT_ERROR("STEP", "stepper_t creation error");
}

/*stepper class*/
stepper_t::stepper_t(movement_profile_t *_move_profile, i2c_dev_t* _enc):move_profile(_move_profile),  enc(_enc)
{
    state=STP::stepper_state_t::PARKED;
    
    reset_absolute_pos_accumulator();

    for(uint16_t i=0; i<STP::MOVE::MAX_STROKE_STEPS; i++)
    {
        stroke_buffer[i].duration0=1;
        stroke_buffer[i].duration1=1;
        stroke_buffer[i].level0=1;
        stroke_buffer[i].level1=0;
    }
    stroke_steady={
        .duration0=1,
        .level0=1,
        .duration1=1,
        .level1=0,
    };

    mutex=xSemaphoreCreateMutex();
    configASSERT(mutex!=NULL);

    set_enabled(false);
    skip_stroke_eval=false;

    tmc_driver=new tmc22_t(TMC::UART::ADDR, TMC::UART::PORT, TMC::GPIOS::RX, TMC::GPIOS::TX);
    if(tmc_driver==nullptr) CRIT_ERROR("TMC", "instance creation error");
    
    esp_err_t err=tmc_driver->configure();
    #if DEBUG_TMC22_MISSING_FAIL
        ESP_ERROR_CHECK(err);
    #else
        if(err!=ESP_OK) CRIT_HALT("TMC", "Config error: %s", esp_err_to_name(err));
    #endif
}

void stepper_t::move_finished_handler()
{
    switch(state)
    {
        case STP::stepper_state_t::OSCILATING:
            continue_osc();
            break;

        case STP::stepper_state_t::IDLE:
            break;

        case STP::stepper_state_t::OSC_START:
        {uint8_t retval=correct_move_to();
            if(retval<2)
            {
                set_state(STP::stepper_state_t::OSCILATING);
                continue_osc();   
            }
            else if(retval==2)
            {
                //fail
                set_state(STP::stepper_state_t::IDLE);
            }}
            break;

        case STP::stepper_state_t::POSITIONING:
            if(correct_move_to()<STP::MOVE::RETVAL_CONTINUE)
                set_state(STP::stepper_state_t::IDLE);
            break;

        case STP::stepper_state_t::PARKING:
            if(this->correct_move_to()<STP::MOVE::RETVAL_CONTINUE)
            {
                set_state(STP::stepper_state_t::PARKED);
                this->set_enabled(false);
            }
            break;
        case STP::stepper_state_t::CALIBRATION:
            set_stall_intr_enabled(false);
            tmc_driver->set_normal_param();
            after_reset_state=STP::stepper_state_t::IDLE;
            set_state(STP::stepper_state_t::FAULT);
            ESP_LOGW("STP", "Move fin in calib");
            break;


        default:
            break;
    }
}

void stepper_t::eestop()
{
    set_enabled(false);
    this->estop();
    after_reset_state=STP::stepper_state_t::PARKED;
}

void stepper_t::estop()
{
    set_stall_intr_enabled(false);
    rmt_disable(rmt_tx);
    tmc_driver->set_normal_param();
    after_reset_state=STP::stepper_state_t::IDLE;
    set_state(STP::stepper_state_t::FAULT);
    ESP_LOGW("FAULT", "estop");
}

void stepper_t::reset()
{
    if(state!=STP::stepper_state_t::FAULT) return;
    rmt_enable(rmt_tx);
    set_state(after_reset_state);
}

void stepper_t::pick_up()
{
    if(state!=STP::stepper_state_t::PARKED) return;//reject if not at parked position
    this->set_state(STP::stepper_state_t::CALIBRATION);
    this->set_enabled(true);

    if(tmc_driver->set_calibration_param()!=ESP_OK)
    {
        this->set_enabled(false);
        after_reset_state=STP::stepper_state_t::PARKED;
        set_state(STP::stepper_state_t::FAULT);
        ESP_LOGW("FAULT", "set_calib");
        return;
    }

    if(as56_get_raw_angle(enc, &last_raw_enctck)!=ESP_OK)
    {
        tmc_driver->set_normal_param();
        after_reset_state=STP::stepper_state_t::PARKED;
        this->set_enabled(false);
        this->set_state(STP::stepper_state_t::FAULT);
        ESP_LOGW("FAULT", "get angle");
        return;
    }
    absolute_enctck=0;

    if(move_constant(STP::MOVE::CAL_MAX_DIST_MM, direction_t::DIR_BACKWARD, STP::MOVE::CAL_SPEED_MMPSEC)!=ESP_OK)
    {
        tmc_driver->set_normal_param();
        after_reset_state=STP::stepper_state_t::IDLE;
        this->set_state(STP::stepper_state_t::FAULT);
        ESP_LOGW("FAULT", "set_normal");
        return;
    }

    vTaskDelay(pdMS_TO_TICKS(STP::MOVE::CAL_BLANKING_MS));
    if(state==STP::stepper_state_t::CALIBRATION) set_stall_intr_enabled(true);

    // this->reset_absolute_pos_accumulator();

    // xSemaphoreTake(global_move_profile->get_mutex(), portMAX_DELAY);
    // float destination_mm=global_move_profile->get_center_mm();
    // xSemaphoreGive(global_move_profile->get_mutex());
    // move_to(destination_mm);
}

void stepper_t::park()
{
    if(state!=STP::stepper_state_t::IDLE) return;//reject if not at IDLE position
    this->set_state(STP::stepper_state_t::PARKING);

    xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
    float destination_mm=move_profile->get_screw();
    xSemaphoreGive(move_profile->get_mutex());
    move_to(destination_mm);
}

void stepper_t::start_oscillations()
{
    if(state!=STP::stepper_state_t::IDLE) return;
    set_state(STP::stepper_state_t::OSC_START);

    xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);

    if(move_profile->get_change_flags()!=0x00) move_profile->recalculate_cycle();
    stroke_t *first_full_stroke=move_profile->get_stroke(1);

    move_profile->set_stroke_idx(1);
    skip_stroke_eval=true;

    xSemaphoreGive(move_profile->get_mutex());

    if(move_to((float)(first_full_stroke->abs_peak_enctck)*STATIC_PARAM::MM_PER_ENCTCK)!=ESP_OK) set_state(STP::stepper_state_t::IDLE);
}

void stepper_t::stop_oscillations()
{
    if(state!=STP::stepper_state_t::OSCILATING) return;

    xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
    move_profile->set_stop_cond(true);
    xSemaphoreGive(move_profile->get_mutex());
}

void stepper_t::stall_detected_handler()
{
    if(state!=STP::stepper_state_t::CALIBRATION) return;

    rmt_disable(rmt_tx);
    rmt_enable(rmt_tx);

    tmc_driver->set_normal_param();

    if(update_absolute_position_enctck()!=ESP_OK)
    {
        after_reset_state=STP::stepper_state_t::IDLE;
        this->set_state(STP::stepper_state_t::FAULT);
        ESP_LOGW("FAULT","update abs in stall");
        return;
    }

    if(absolute_enctck>5)
    {
        after_reset_state=STP::stepper_state_t::IDLE;
        this->set_state(STP::stepper_state_t::FAULT);
        ESP_LOGW("FAULT", "enc wrap/dir err: %ld", (long)absolute_enctck);
        return;
    }

    float total_travel_mm=(absolute_enctck<0)?((float)(-absolute_enctck)*STATIC_PARAM::MM_PER_ENCTCK):0.0f;
    float measured_screw_mm=total_travel_mm-STATIC_PARAM::HARDSTOP_OFFSET_MM;
    absolute_enctck=-(int32_t)lroundf(STATIC_PARAM::HARDSTOP_OFFSET_MM/STATIC_PARAM::MM_PER_ENCTCK);

    xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
    esp_err_t screw_err=move_profile->set_screw(&measured_screw_mm);
    float destination_mm=move_profile->get_center_mm();
    xSemaphoreGive(move_profile->get_mutex());

    if(screw_err!=ESP_OK)
    {
        after_reset_state=STP::stepper_state_t::IDLE;
        this->set_state(STP::stepper_state_t::FAULT);
        ESP_LOGW("FAULT", "set screw err: %.3f", measured_screw_mm);
        return;
    }

    this->set_state(STP::stepper_state_t::POSITIONING);
    if(move_to(destination_mm)!=ESP_OK)
    {
        after_reset_state=STP::stepper_state_t::IDLE;
        this->set_state(STP::stepper_state_t::FAULT);
        ESP_LOGW("FAULT", "move to");
    }
}

void stepper_t::start_procedure()
{

}

void stepper_t::stop_procedure()
{

}

void stepper_t::continue_osc()
{
    if(update_absolute_position_enctck()!=ESP_OK)
    {
        set_state(STP::stepper_state_t::IDLE);
        return;
    }

        #if DEBUG_GATHER_ENC_DATA
        xQueueSend(log_queue, &absolute_enctck, portMAX_DELAY);
        #endif

    xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
    if(move_profile->get_stroke_idx()==0)//start of period
    {
        if(move_profile->get_stop_cond())
        {//stop oscilating
            move_profile->set_stop_cond(false);
            move_profile->reset_stroke_idx();

            //move to default position
            set_state(STP::stepper_state_t::POSITIONING);
            float center=move_profile->get_center_mm();
            xSemaphoreGive(move_profile->get_mutex());

            move_to(center);
            return;
        }
    }

    //check for updates
    uint8_t change_flags=move_profile->get_change_flags();
    if(change_flags!=0x00)//anything
    {
        move_profile->recalculate_cycle();
        skip_stroke_eval=true;

        if((change_flags&(1<<STP_CHNGEFLG_CENT))!=0x00)//center change
        {
            stroke_t *stroke1=move_profile->get_stroke(1);
            float new_peak=(float)(stroke1->abs_peak_enctck)/STATIC_PARAM::ENCTCK_PER_MM;
            xSemaphoreGive(move_profile->get_mutex());
            
            set_state(STP::stepper_state_t::OSC_START);
            move_profile->set_stroke_idx(1);
            move_to(new_peak);
            return;
        }
    }
    
    if(skip_stroke_eval)
    {
        skip_stroke_eval=false;
        xSemaphoreGive(move_profile->get_mutex());
    }
    else
    {
        stroke_t *prev_stroke=move_profile->get_current_stroke();//this is before incr_stroke
        xSemaphoreGive(move_profile->get_mutex());

        //dynamic correction
        int32_t error_enctck;
        if(prev_stroke->direction==direction_t::DIR_FORWARD)
            error_enctck=prev_stroke->abs_peak_enctck-absolute_enctck;
        else    
            error_enctck=absolute_enctck-prev_stroke->abs_peak_enctck;

        int32_t error_steps=(int32_t)((float)error_enctck/STATIC_PARAM::ENCTCK_PER_USTEP);
        
        //error counter
        if(error_steps>STP::MOVE::CORRSTA_THR_STEPS)
            prev_stroke->errors_sign_num++;//undershoot
        else if(error_steps<-STP::MOVE::CORRSTA_THR_STEPS)
            prev_stroke->errors_sign_num--;
        else prev_stroke->errors_sign_num=0;

        //apply static correction
        if(prev_stroke->errors_sign_num>=STP::MOVE::CORRSTA_THR_PERIODS)
        {//consistent undeshoot
            prev_stroke->errors_sign_num=0;
            prev_stroke->steps_corr_static+=STP::MOVE::CORRSTA_CRMNT_STEPS;

            if(prev_stroke->steps_corr_static>STP::MOVE::CORRSTA_MAX_STEPS)//anti-windup check
                prev_stroke->steps_corr_static=STP::MOVE::CORRSTA_MAX_STEPS;

        }else if(prev_stroke->errors_sign_num<=-STP::MOVE::CORRSTA_THR_PERIODS)
        {//consistent overshoot
            prev_stroke->errors_sign_num=0;
            prev_stroke->steps_corr_static-=STP::MOVE::CORRSTA_CRMNT_STEPS;

            if(prev_stroke->steps_corr_static<-STP::MOVE::CORRSTA_MAX_STEPS)//anti-windup check
                prev_stroke->steps_corr_static=-STP::MOVE::CORRSTA_MAX_STEPS;
        }
    }

    

    xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
    move_profile->incr_stroke_idx();
    stroke_t *next_stroke=move_profile->get_current_stroke();
    xSemaphoreGive(move_profile->get_mutex());

    set_direction(next_stroke->direction);

    int32_t diff_enctck=next_stroke->abs_peak_enctck-absolute_enctck;
    int32_t _steps=(int32_t)(fabsf((float)(diff_enctck)/STATIC_PARAM::ENCTCK_PER_USTEP));
    int32_t steps_to_target=_steps+next_stroke->steps_corr_static;

    if(steps_to_target<1 || steps_to_target>STP::MOVE::MAX_STROKE_STEPS) 
    {
        set_state(STP::stepper_state_t::IDLE);
        ESP_LOGW("OSC", "Step_error %d", steps_to_target);
        return;
    }

    if(execute_move((uint32_t)steps_to_target, next_stroke->direction, next_stroke->total_time_us)!=ESP_OK)
        set_state(STP::stepper_state_t::IDLE);
}    

esp_err_t stepper_t::move_to(float destination_mm, float speed_mmpsec)
{
    //state validation in higher level
    xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
    float screw=move_profile->get_screw();
    xSemaphoreGive(move_profile->get_mutex());

    if(speed_mmpsec<0.0f || destination_mm<0.0f || destination_mm>screw) return ESP_ERR_INVALID_ARG;
    this->update_absolute_position_enctck();
    float distance=destination_mm-this->get_current_pos_mm();

    if(distance_to_uSteps(distance)==0) return ESP_OK; //already there

    direction_t dir=(distance>0.0f) ? direction_t::DIR_FORWARD : direction_t::DIR_BACKWARD;
    distance=fabsf(distance);

    uint32_t total_time_us=(uint32_t)(distance/speed_mmpsec*1000000.0f);
    
    moveto_corr_retry_cntr=0;
    moveto_corr_dest_enctck=(int32_t)(destination_mm*STATIC_PARAM::ENCTCK_PER_MM);

    moveto_corr_last_step_time=2;

    return move(distance, dir, total_time_us, &moveto_corr_last_step_time);
}

/*performs a correcting "crawl" at the end of move_to() procedure     */
/*return value:                                                       */
/*0 - stopped correction - limited retries                            */
/*1 - stopped correction - reached target                             */
/*2 - error                                                           */
/*3 - performed stroke, check again (STP_MOVETO_CORR_RETVAL_CONTINUE) */
uint8_t stepper_t::correct_move_to()
{
    //reached number of retries limit
    if(moveto_corr_retry_cntr>=STP::MOVE::CORR_MAX_RETRY) return 0; 

    if(this->update_absolute_position_enctck()!=ESP_OK) return 2; //bus fail, stop correction

    int32_t error_enctk=moveto_corr_dest_enctck-absolute_enctck;
    float abs_error_mm=fabsf(float(error_enctk)*STATIC_PARAM::MM_PER_ENCTCK);

    //satifactory position reached
    if(abs_error_mm<=STP::MOVE::CORR_POS_TOLERANACE_MM) return 1; 
    
    //correction
    moveto_corr_retry_cntr++;
    direction_t dir=(error_enctk>0)? direction_t::DIR_FORWARD :direction_t::DIR_BACKWARD;
    set_direction(dir);
       
    rmt_transmit_config_t rmt_tx_cfg={};
    uint32_t corr_steps=distance_to_uSteps(abs_error_mm);
    if(corr_steps==0) return 1; //sub-1 ustep protection, counts as succes
    rmt_tx_cfg.loop_count=corr_steps;

    uint16_t step_time=(moveto_corr_last_step_time<50) ? 200 : moveto_corr_last_step_time;//floor step_time at 200 us
    
    stroke_steady.duration0=step_time/2;
    stroke_steady.duration1=step_time-stroke_steady.duration0;

    if(rmt_transmit(rmt_tx, copy_encoder, &stroke_steady, sizeof(stroke_steady), &rmt_tx_cfg)!=ESP_OK) 
            return 2;//stop correction (error)
    else    return STP::MOVE::RETVAL_CONTINUE;//continue correction/one more check
}

//low level relative move function
esp_err_t stepper_t::move(float distance, direction_t direction, uint32_t total_time_us, uint16_t* last_step_time)
{
    if(state==STP::stepper_state_t::IDLE || state==STP::stepper_state_t::PARKED) return ESP_ERR_INVALID_STATE; //reject commands
    return execute_move(distance_to_uSteps(distance), direction, total_time_us, last_step_time);
}

//ramp-up from 2*tcoast to tcoast in 25% of the steps, coast for 50% and decelerate for further 25%
//low-level (private)
esp_err_t stepper_t::execute_move(uint32_t steps, direction_t direction, uint32_t total_time_us, uint16_t* last_step_time)
{
    //command rejection in higher level
    if(steps>STP::MOVE::MAX_STROKE_STEPS || steps==0 || total_time_us==0) return ESP_ERR_INVALID_ARG;
    set_direction(direction);

    uint32_t ramp_steps=steps/4;
    uint32_t cruise_time;

    //short move bypass
    if(ramp_steps<2)
    {
        ramp_steps=0;
        cruise_time=total_time_us/steps;
    }
    else cruise_time=(total_time_us*4)/(5*steps);
    if(cruise_time<2) cruise_time=2;

    uint32_t decel_steps_start=steps-ramp_steps;
    uint32_t accel_steps_end=ramp_steps;
    uint16_t step_time=0;

    for(uint32_t i=0; i<steps; i++)
    {
        if(i<accel_steps_end) step_time=(2*cruise_time)-((cruise_time*i)/ramp_steps);
        else
        {
            if(i>decel_steps_start) step_time=cruise_time+(cruise_time*(i-decel_steps_start)/ramp_steps);
            else step_time=cruise_time;
        }

        stroke_buffer[i].duration0=step_time/2;
        stroke_buffer[i].duration1=step_time-stroke_buffer[i].duration0;
    }
    if(last_step_time!=nullptr) *last_step_time=step_time;

    rmt_transmit_config_t rmt_tx_cfg={};
    return rmt_transmit(rmt_tx, copy_encoder, stroke_buffer, steps*sizeof(rmt_symbol_word_t), &rmt_tx_cfg);
}

void stepper_t::set_enabled(bool _enabled)
{
    enabled=_enabled;
    if(enabled) gpio_set_level(TMC::GPIOS::EN, TMC::GPIOS::ENABLED_LVL);
    else        gpio_set_level(TMC::GPIOS::EN, !TMC::GPIOS::ENABLED_LVL);
}

void stepper_t::set_direction(direction_t direction)
{
    #if SETTING_MOTOR_REVERSE
        if(direction==DIR_FORWARD) gpio_set_level(TMC::GPIOS::DIR, 1);
        else gpio_set_level(TMC::GPIOS::DIR, 0);
    #else
        if(direction==DIR_FORWARD) gpio_set_level(TMC::GPIOS::DIR, 0);
        else gpio_set_level(TMC::GPIOS::DIR, 1);
    #endif

    esp_rom_delay_us(1);//safety
}

//trigger ONLY while parked
void stepper_t::reset_absolute_pos_accumulator()
{
    xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
    float screw=move_profile->get_screw();
    xSemaphoreGive(move_profile->get_mutex());

    as56_get_raw_angle(enc, &last_raw_enctck);
    absolute_enctck=screw*STATIC_PARAM::ENCTCK_PER_MM;
    update_absolute_position_enctck();
}

esp_err_t stepper_t::update_absolute_position_enctck()
{
    uint16_t current_raw;
    esp_err_t err=as56_get_raw_angle(enc, &current_raw);
    if(err!=ESP_OK) return err;

    int32_t delta=(int32_t)current_raw-(int32_t)last_raw_enctck;

    //wrap around
    if(delta>2048) delta-=4096;
    else if(delta<-2048) delta+=4096;

    absolute_enctck-=delta;
    last_raw_enctck=current_raw;
    return ESP_OK;
}

void stepper_t::enable()
{
    this->set_enabled(true);
    this->reset_absolute_pos_accumulator();
}

void stepper_t::disable()
{
    this->set_enabled(false);
}

void stepper_t::set_state(STP::stepper_state_t new_state)
{
    if(state!=new_state)
    {
        // ESP_LOGI("State", "%d->%d", state, new_state);
        state=new_state;
        schedule_state_message(new_state);
        
    }
}

esp_err_t stepper_t::move_constant(float distance, direction_t direction, float speed_mmpsec)
{
    if(state==STP::stepper_state_t::IDLE || state==STP::stepper_state_t::PARKED || state==STP::stepper_state_t::FAULT) return ESP_ERR_INVALID_STATE;
    if(distance<=0.0f || speed_mmpsec<=0.0f) return ESP_ERR_INVALID_ARG;

    uint32_t steps=distance_to_uSteps(distance);
    if(steps==0) return ESP_ERR_INVALID_ARG;

    uint32_t total_time_us=(uint32_t)((distance/speed_mmpsec)*1000000.0f);
    uint16_t step_time=total_time_us/steps;
    if(step_time<2) step_time=2;

    set_direction(direction);
    stroke_steady.duration0=step_time/2;
    stroke_steady.duration1=step_time-stroke_steady.duration0;

    rmt_transmit_config_t rmt_tx_cfg={};
    rmt_tx_cfg.loop_count=steps;

    return rmt_transmit(rmt_tx, copy_encoder, &stroke_steady, sizeof(stroke_steady), &rmt_tx_cfg);
}

void stepper_t::set_stall_intr_enabled(bool _enabled)
{
    if(_enabled) gpio_intr_enable(TMC::GPIOS::DIAG);
    else gpio_intr_disable(TMC::GPIOS::DIAG);
}

#if DEBUG_TMC_SG_MONITOR
esp_err_t stepper_t::debug_poll_calib(uint16_t *sg_result, uint32_t *tstep)
{
    update_absolute_position_enctck();
    esp_err_t err=tmc_driver->benchtest_read_sg_result(sg_result);
    if(err!=ESP_OK) return err;
    return tmc_driver->benchtest_read_tstep(tstep);
}
#endif