#include "header.h"
movement_profile_t *global_move_profile;

movement_profile_t::movement_profile_t(float _frequency, float _amplitude,
float _center, float _lower_limit, float _upper_limit)
:frequency_hz(_frequency), amplitude_mm(_amplitude), center_mm(_center), 
lower_limit_mm(_lower_limit), upper_limit_mm(_upper_limit)
{
    mutex=xSemaphoreCreateMutex();
    if(mutex==NULL) CRIT_ERROR("MProfile", "mutex creation error");
    
    this->adjust_default_settings();

    reset_cycle_idx();
    stop_cond=false;

    cycle[0][0].direction=DIR_FORWARD;
    cycle[0][1].direction=DIR_BACKWARD;
    cycle[0][2].direction=DIR_FORWARD;

    cycle[1][0].direction=DIR_FORWARD;
    cycle[1][1].direction=DIR_BACKWARD;
    cycle[1][2].direction=DIR_FORWARD;

    active_cycle=1;
    recalculate_inactive_cycle();
    active_cycle=0;
    scheduled_switch=false;
}

void movement_profile_t::adjust_default_settings()
{
    /*default values checking*/
    /*center and amplitude are codependent*/
    /*center is adjusted only on the limits*/
    /*amplitdude is adjusted based on limits and center*/
    if(center_mm<lower_limit_mm)
    {
        center_mm=lower_limit_mm+2;
        #if DEBUG_MOV_OVERRIDE_MSG
        ESP_LOGW("MOV", "center override: %0.2f", amplitude_mm);
        #endif
    }
    else if(center_mm>get_abs_upper_limit_mm())
    {
        center_mm=lower_limit_mm-2;
        #if DEBUG_MOV_OVERRIDE_MSG
        ESP_LOGW("MOV", "center override: %0.2f", amplitude_mm);
        #endif
    }

    if((center_mm-amplitude_mm/2)<lower_limit_mm)
    {//too small amplitude
        amplitude_mm=2*(center_mm-lower_limit_mm);

        #if DEBUG_MOV_OVERRIDE_MSG
        ESP_LOGW("MOV", "amplitude override: %0.2f", amplitude_mm);
        #endif
    }
    else if((center_mm+amplitude_mm/2)>get_abs_upper_limit_mm())
    {
        amplitude_mm=2*(get_abs_upper_limit_mm()-center_mm);
        #if DEBUG_MOV_OVERRIDE_MSG
        ESP_LOGW("MOV", "amplitude override: %0.2f", amplitude_mm);
        #endif
    }
}


bool movement_profile_t::crement_frequency_hz(bool incr)
{
    if(incr)//increment
    {
        if((frequency_hz+STP_OSC_FREQ_CREMENT_HZ)>STP_OSC_MAX_FREQ_HZ) return false;
        else
        {
            frequency_hz+=STP_OSC_FREQ_CREMENT_HZ;
            global_move_profile->recalculate_inactive_cycle();
            return true;
        }
    }
    else//decrement
    {
        if((frequency_hz-STP_OSC_FREQ_CREMENT_HZ)<STP_OSC_MIN_FREQ_HZ) return false;
        else
        {
            frequency_hz-=STP_OSC_FREQ_CREMENT_HZ;
            global_move_profile->recalculate_inactive_cycle();
            return true;
        }
    }
}

bool movement_profile_t::crement_amplitude_mm(bool incr)
{
    if(incr)//increment
    {
        float new_amp=amplitude_mm+STP_OSC_AMPL_CREMENT_MM;
        if(new_amp>STP_OSC_MAX_AMPL_MM ||
        (center_mm+new_amp/2)>get_abs_upper_limit_mm() ||
        (center_mm-new_amp/2)<lower_limit_mm) return false;
        else
        {
            amplitude_mm+=STP_OSC_AMPL_CREMENT_MM;
            global_move_profile->recalculate_inactive_cycle();
            return true;
        }
    }
    else//decrement
    {
        if((amplitude_mm-STP_OSC_AMPL_CREMENT_MM)<STP_OSC_MIN_AMPL_MM) return false;
        else
        {
            amplitude_mm-=STP_OSC_AMPL_CREMENT_MM;
            global_move_profile->recalculate_inactive_cycle();
            return true;
        }
    }
}

bool movement_profile_t::crement_center_mm(bool incr)
{
    if(incr)//increment
    {
        if((center_mm+STP_OSC_CNTR_CREMENT_MM+amplitude_mm/2)>get_abs_upper_limit_mm()) return false;
        else
        {
            center_mm+=STP_OSC_CNTR_CREMENT_MM;
            return true;
        }
    }
    else//decrement
    {
        if((center_mm-STP_OSC_CNTR_CREMENT_MM-amplitude_mm/2)<lower_limit_mm) return false;
        else
        {
            center_mm-=STP_OSC_CNTR_CREMENT_MM;
            return true;
        }
    }
}

bool movement_profile_t::crement_lower_limit_mm(bool incr)
{
    if(incr)//increment
    {
        if((center_mm-amplitude_mm/2)<(lower_limit_mm+STP_OSC_LLIM_CREMENT_MM)) return false;
        else 
        {
            lower_limit_mm+=STP_OSC_LLIM_CREMENT_MM;
            return true;
        }
    }
    else//decrement
    {
        if((lower_limit_mm-STP_OSC_LLIM_CREMENT_MM)<0.0f) return false;
        else
        {
            lower_limit_mm-=STP_OSC_LLIM_CREMENT_MM;
            return true;
        }
    }
}

bool movement_profile_t::crement_upper_limit_mm(bool incr)
{
    if(incr)//increment
    {
        //this will be established via homing. for now hardcoded screw position
        if((TABLE_SCREW_MM-upper_limit_mm-STP_OSC_ULIM_CREMENT_MM)<(center_mm+amplitude_mm/2)) return false;
        else
        {
            upper_limit_mm+=STP_OSC_ULIM_CREMENT_MM;
            return true;
        }
    }
    else//decrement
    {
        if((upper_limit_mm-STP_OSC_ULIM_CREMENT_MM)<0.0f) return false;
        else
        {
            upper_limit_mm-=STP_OSC_ULIM_CREMENT_MM;
            return true;
        }
    }
}

void movement_profile_t::recalculate_inactive_cycle()
{
    cycle[!active_cycle][0].steps_num=distance_to_uSteps(amplitude_mm/2.0f);
    cycle[!active_cycle][1].steps_num=distance_to_uSteps(amplitude_mm);
    cycle[!active_cycle][2].steps_num=cycle[!active_cycle][0].steps_num;

    uint16_t step_time_us=frequency_to_step_time_us(frequency_hz, 
        2*cycle[!active_cycle][0].steps_num+cycle[!active_cycle][1].steps_num);
    
    cycle[!active_cycle][0].step_time_us=step_time_us;
    cycle[!active_cycle][1].step_time_us=step_time_us;
    cycle[!active_cycle][2].step_time_us=step_time_us;

    cycle[!active_cycle][0].correcting_steps=0;
    cycle[!active_cycle][1].correcting_steps=0;
    cycle[!active_cycle][2].correcting_steps=0;

    scheduled_switch=true;
}

void movement_profile_t::switch_cycles()
{
    if(scheduled_switch)
    {
        active_cycle=!active_cycle;
        scheduled_switch=false;
    }
}

void movement_profile_t::incr_cycle_idx()
{
    cycle_idx=(cycle_idx+1)%3;
}

uint32_t distance_to_uSteps(float distance_mm)
{
    float steps=(distance_mm*FULLSTEPS_PER_ROT*USTEP_MULT)/PINION_CIRC;
    return (uint32_t)(steps + 0.5f);
}

uint16_t frequency_to_step_time_us(float frequency_hz, uint32_t steps_per_period)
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

void movement_profile_t::set_stroke_correction(int32_t correction)
{
    uint8_t prev=cycle_idx-1;
    if(prev==255) prev=2;

    cycle[active_cycle][prev].correcting_steps+=correction;
    if(cycle[active_cycle][prev].correcting_steps>STP_CORR_MAX_USTEPS)
        cycle[active_cycle][prev].correcting_steps=STP_CORR_MAX_USTEPS;
    else if(cycle[active_cycle][prev].correcting_steps<-STP_CORR_MAX_USTEPS)
        cycle[active_cycle][prev].correcting_steps=-STP_CORR_MAX_USTEPS;
}

stroke_t movement_profile_t::get_prev_active_stroke()
{
    uint8_t prev=cycle_idx-1;
    if(prev==255) prev=2;

    return cycle[active_cycle][prev];
}