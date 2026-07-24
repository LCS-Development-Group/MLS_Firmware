#include "header.h"
#include <math.h>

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
            {stepper_state_t state=stepper->get_state();
            switch(state)
            {
                case stepper_state_t::OSCILATING:
                    stepper->continue_osc();
                    break;

                case stepper_state_t::IDLE:
                    break;

                case stepper_state_t::OSC_START:
                {uint8_t retval=stepper->correct_move_to();
                    if(retval<2)
                    {
                        stepper->set_state(stepper_state_t::OSCILATING);
                        stepper->continue_osc();   
                    }
                    else if(retval==2)
                    {
                        //fail
                        stepper->set_state(stepper_state_t::IDLE);
                    }}
                    break;

                case stepper_state_t::POSITIONING:
                    if(stepper->correct_move_to()<STP_MOVETO_CORR_RETVAL_CONTINUE)
                        stepper->set_state(stepper_state_t::IDLE);
                    break;

                case stepper_state_t::PARKING:
                    if(stepper->correct_move_to()<STP_MOVETO_CORR_RETVAL_CONTINUE)
                    {
                        stepper->set_state(stepper_state_t::PARKED);
                        stepper->set_enabled(false);
                    }
                    break;

                case stepper_state_t::PARKED:
                    //do nothing
                    break;
            }}
            break;
        case STP_NTCODE_ESTOP://warning, this slams the table
            stepper->set_enabled(false);
            stepper->set_state(stepper_state_t::PARKED);
            break;

        case STP_NTCODE_START_OSC:
            stepper->start_oscillations();
            break;

        case STP_NTCODE_STOP_OSC:
            stepper->stop_oscillations();
            break;
            
        case STP_NTCODE_PICK_UP:
            stepper->set_enabled(true);
            stepper->pick_up();
            break;
            
        case STP_NTCODE_PUT_DOWN:
            stepper->put_down();
            break;
            
        case STP_NTCODE_ENABLE:
            stepper->set_enabled(true);
            stepper->reset_aboslute_pos_accumulator();
            break;
            
        case STP_NTCODE_DISABLE:
            stepper->set_enabled(false);
            break;

        case STP_NTCODE_DEBUG:
            stepper->move(10.0f, DIR_FORWARD, 1000);
            break;
            
        default:
            break;
        }
        xSemaphoreGive(stepper->get_mutex());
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

    /*stepper_t class instace*/    
    global_move_profile=new movement_profile_t(
        STP_OSC_DEF_FREQ_HZ,
        STP_OSC_DEF_AMPL_MM,
        STP_OSC_DEF_CNTR_MM,
        STP_OSC_DEF_LLIM_MM,
        STP_OSC_DEF_ULIM_MM
    );
    if(global_move_profile==nullptr) CRIT_ERROR("STEP", "move_profile creation error");

    stepper=new stepper_t(global_move_profile, enc_dev);
    if(stepper==nullptr) CRIT_ERROR("STEP", "stepper_t creation error");
}

/*stepper class*/
stepper_t::stepper_t(movement_profile_t *_move_profile, i2c_dev_t* _enc):move_profile(_move_profile),  enc(_enc)
{
    state=stepper_state_t::PARKED;
    
    reset_aboslute_pos_accumulator();

    for(uint16_t i=0; i<STP_MAX_STROKE_STEPS; i++)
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
    if(mutex==NULL) CRIT_ERROR("STEP", "Mutex creation error");

    set_enabled(false);

    tmc_driver=new tmc22_t(TMC_ADDR, TMC_PORT, TMC_RX_GPIO, TMC_TX_GPIO);
    if(tmc_driver==nullptr) CRIT_ERROR("TMC", "instance creation error");
    
    ESP_ERROR_CHECK(tmc_driver->configure());
}


void stepper_t::pick_up()
{
    if(state!=stepper_state_t::PARKED) return;//reject if not at parked position
    this->state=stepper_state_t::POSITIONING;

    stepper->reset_aboslute_pos_accumulator();

    xSemaphoreTake(global_move_profile->get_mutex(), portMAX_DELAY);
    float destination_mm=global_move_profile->get_center_mm();
    xSemaphoreGive(global_move_profile->get_mutex());
    move_to(destination_mm);
}

void stepper_t::put_down()
{
    if(state!=stepper_state_t::IDLE) return;//reject if not at IDLE position
    this->state=stepper_state_t::PARKING;

    float destination_mm=TABLE_SCREW_MM;
    move_to(destination_mm);
}

void stepper_t::start_oscillations()
{
    if(state!=stepper_state_t::IDLE) return;
    state=stepper_state_t::OSC_START;

    xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
    stroke_t *first_full_stroke=move_profile->get_active_stroke(1);
    //this should be already recalculated
    xSemaphoreGive(move_profile->get_mutex());

    if(move_to((float)(first_full_stroke->abs_peak_enctck)*STP_MM_PER_ENCTCK)!=ESP_OK) state=stepper_state_t::IDLE;
}

void stepper_t::stop_oscillations()
{
    if(state!=stepper_state_t::OSCILATING) return;

    xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
    move_profile->set_stop_cond(true);
    xSemaphoreGive(move_profile->get_mutex());
}

void stepper_t::continue_osc()
{
    if(update_absolute_position_enctck()!=ESP_OK)
    {
        state=IDLE;
        return;
    }

    xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
    if(move_profile->get_stroke_idx()==0)//start of period
    {
        if(move_profile->get_stop_cond())
        {//stop oscilating
            move_profile->set_stop_cond(false);
            move_profile->reset_stroke_idx();

            //move to default position
            state=stepper_state_t::POSITIONING;
            float center=move_profile->get_center_mm();
            xSemaphoreGive(move_profile->get_mutex());

            move_to(center);
            return;
        }

        if(move_profile->get_scheduled_switch())
            move_profile->switch_stroke_buffers();
    }

    stroke_t *prev_stroke=move_profile->get_current_active_stroke();//this is before incr_stroke
    xSemaphoreGive(move_profile->get_mutex());

    //dynamic correction
    int32_t error_enctck=prev_stroke->abs_peak_enctck-absolute_enctck;
    int32_t error_steps=(int32_t)((float)error_enctck/STP_ENCTCK_PER_USTEP);
    
    //positive error means falling short
    if(prev_stroke->direction==direction_t::DIR_FORWARD) error_steps=-error_steps;

    //error counter
    if(error_steps>STP_OSC_CORRSTA_THR_STEPS)
        prev_stroke->errors_sign_num++;//undershoot
    else if(error_steps<-STP_OSC_CORRSTA_THR_STEPS)
        prev_stroke->errors_sign_num--;
    else prev_stroke->errors_sign_num=0;

    //apply static correction
    if(prev_stroke->errors_sign_num>=STP_OSC_CORRSTA_THR_PERIODS)
    {//consistent undeshoot
        prev_stroke->errors_sign_num=0;
        prev_stroke->steps_corr_static+=STP_OSC_CORRSTA_CRMNT_STEPS;

        if(prev_stroke->steps_corr_static>STP_OSC_CORRSTA_MAX_STEPS)//anti-windup check
            prev_stroke->steps_corr_static=STP_OSC_CORRSTA_MAX_STEPS;

    }else if(prev_stroke->errors_sign_num<=-STP_OSC_CORRSTA_THR_PERIODS)
    {//consistent overshoot
        prev_stroke->errors_sign_num=0;
        prev_stroke->steps_corr_static-=STP_OSC_CORRSTA_CRMNT_STEPS;

        if(prev_stroke->steps_corr_static<-STP_OSC_CORRSTA_MAX_STEPS)//anti-windup check
            prev_stroke->steps_corr_static=-STP_OSC_CORRSTA_MAX_STEPS;
    }

    xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
    move_profile->incr_stroke_idx();
    stroke_t *next_stroke=move_profile->get_current_active_stroke();
    xSemaphoreGive(move_profile->get_mutex());

    set_direction(next_stroke->direction);

    error_enctck=next_stroke->abs_peak_enctck-absolute_enctck;
    error_steps=(int32_t)(fabsf((float)error_enctck/STP_ENCTCK_PER_USTEP));
    int32_t steps_to_target=error_steps+next_stroke->steps_corr_static;

    if(steps_to_target<1 || steps_to_target>STP_MAX_STROKE_STEPS) 
    {
        state=stepper_state_t::IDLE;
        ESP_LOGW("OSC", "Step_error %d", steps_to_target);
        return;
    }

    if(execute_move((uint32_t)steps_to_target, next_stroke->direction, next_stroke->total_time_us)!=ESP_OK)
        state=stepper_state_t::IDLE;
}    

// void stepper_t::continue_osc()
// {
//     xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
//     apply_stroke_correction();

//     if(move_profile->get_cycle_idx()==0)//overflow so we check for stop_cond, buffer_switch etc.
//     {//beggining of the cycle
//         if(move_profile->get_stop_cond())
//         {
//             state=IDLE;
//             move_profile->set_stop_cond(false);
//             move_profile->reset_cycle_idx();
//             xSemaphoreGive(move_profile->get_mutex());
//             return;
//         }
//         if(move_profile->get_scheduled_switch())//there was a change
//             move_profile->switch_cycles();
//     }
//     stroke_t next_stroke=move_profile->get_next_active_stroke();
//     move_profile->incr_cycle_idx();
//     xSemaphoreGive(move_profile->get_mutex());

//     rmt_transmit_config_t rmt_tx_cfg={};

//     int32_t corrected_steps=next_stroke.steps_num+next_stroke.correcting_steps;
//     if(corrected_steps<1) corrected_steps=1;
//     rmt_tx_cfg.loop_count=corrected_steps;
//     single_step.duration0=next_stroke.step_time_us/2;
//     single_step.duration1=next_stroke.step_time_us-single_step.duration0;
//     set_direction(next_stroke.direction);

//     ESP_ERROR_CHECK(rmt_transmit(rmt_tx, copy_encoder, &single_step, sizeof(single_step), &rmt_tx_cfg));
// }   
    
// void stepper_t::apply_stroke_correction()
// {
    
//     uint16_t enctck;
//     if(as56_get_raw_angle(enc_dev, &enctck)!=ESP_OK) return;
//     #if DEBUG_GATHER_ENC_DATA
//     xQueueSend(log_queue, &enctck, 0);
//     #endif

//     int32_t encoder_delta=(int32_t)enctck;

//     if(encoder_delta>2048) encoder_delta-=4096;
//     else if(encoder_delta<-2048) encoder_delta+=4096;
//     if(encoder_delta<0) encoder_delta=-encoder_delta;



//     stroke_t prev_stroke=move_profile->get_prev_active_stroke();
//     int32_t expected_enctck=(int32_t)(prev_stroke.steps_num*STP_ENCTCK_PER_USTEP);
//     int32_t error=expected_enctck-encoder_delta;

//     if(error>STP_CORR_HIST_ENCTCK) move_profile->set_stroke_correction(STP_CORR_USTEPS);
//     else if(error<(-STP_CORR_HIST_ENCTCK)) move_profile->set_stroke_correction(-STP_CORR_USTEPS);
// }

esp_err_t stepper_t::move_to(float destination_mm, float speed_mmpsec)
{
    //state validation in higher level
    if(speed_mmpsec<0.0f || destination_mm<0.0f || destination_mm>(TABLE_SCREW_MM)) return ESP_ERR_INVALID_ARG;
    this->update_absolute_position_enctck();
    float distance=destination_mm-this->get_current_pos_mm();

    if(distance_to_uSteps(distance)==0)//already there
    {
        state=(state==stepper_state_t::PARKING) ? stepper_state_t::PARKED : stepper_state_t::IDLE;
        return ESP_OK;
    }

    direction_t dir=(distance>0.0f) ? direction_t::DIR_FORWARD : direction_t::DIR_BACKWARD;
    distance=fabsf(distance);

    uint32_t total_time_us=(uint32_t)(distance/speed_mmpsec*1000000.0f);
    
    moveto_corr_retry_cntr=0;
    moveto_corr_dest_enctck=(int32_t)(destination_mm*STP_ENCTCK_PER_MM);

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
    if(moveto_corr_retry_cntr>=STP_MOVETO_CORR_MAX_RETRY) return 0; 

    if(this->update_absolute_position_enctck()!=ESP_OK) return 2; //bus fail, stop correction
    //printf("corr x=%0.2fmm\n", get_current_pos_mm());

    int32_t error_enctk=moveto_corr_dest_enctck-absolute_enctck;
    float abs_error_mm=fabsf(float(error_enctk)*STP_MM_PER_ENCTCK);

    //satifactory position reached
    if(abs_error_mm<=STP_MOVETO_CORR_POS_TOLERNACE_MM) return 1; 
    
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
    else    return STP_MOVETO_CORR_RETVAL_CONTINUE;//continue correction/one more check
}

//low level relative move function
esp_err_t stepper_t::move(float distance, direction_t direction, uint32_t total_time_us, uint16_t* last_step_time)
{
    if(state==stepper_state_t::IDLE || state==stepper_state_t::PARKED) return ESP_ERR_INVALID_STATE; //reject commands
    return execute_move(distance_to_uSteps(distance), direction, total_time_us, last_step_time);
}

//ramp-up from 2*tcoast to tcoast in 25% of the steps, coast for 50% and decelerate for further 25%
//low-level (private)
esp_err_t stepper_t::execute_move(uint32_t steps, direction_t direction, uint32_t total_time_us, uint16_t* last_step_time)
{
    //command rejection in higher level
    if(steps>STP_MAX_STROKE_STEPS || steps==0 || total_time_us==0) return ESP_ERR_INVALID_ARG;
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

float stepper_t::enc_pos_to_distance(uint16_t start_enc, uint16_t stop_enc)
{
    int32_t delta_enc=(int32_t)stop_enc-(int32_t)start_enc;
    if(delta_enc>2048) delta_enc-=4096;
    else if(delta_enc<-2048) delta_enc+=4096;
    float distance_mm=((float)delta_enc/4096.0f*PINION_CIRC);
    return distance_mm;
}

void stepper_t::set_enabled(bool _enabled)
{
    enabled=_enabled;
    if(enabled) gpio_set_level(TMC_EN_GPIO, TMC_ENABLED_LVL);
    else        gpio_set_level(TMC_EN_GPIO, !TMC_ENABLED_LVL);
}

void stepper_t::set_direction(direction_t direction)
{
    if(direction==DIR_FORWARD) gpio_set_level(DIR_GPIO, 1);
    else gpio_set_level(DIR_GPIO, 0);

    esp_rom_delay_us(1);//safety
}

//trigger ONLY while parked
void stepper_t::reset_aboslute_pos_accumulator()
{
    as56_get_raw_angle(enc, &last_raw_enctck);
    absolute_enctck=TABLE_SCREW_MM*STP_ENCTCK_PER_MM;//replace with homing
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

