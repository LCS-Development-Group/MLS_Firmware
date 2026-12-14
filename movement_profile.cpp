#include "header.h"
movement_profile_t *global_move_profile;

movement_profile_t::movement_profile_t(float _frequency, float _amplitude,
float _center, float _lower_limit, float _upper_limit)
:frequency_hz(_frequency), amplitude_mm(_amplitude), center_mm(_center), 
lower_limit_mm(_lower_limit), upper_limit_mm(_upper_limit)
{
    screw_mm=18.0f;//debug

    mutex=xSemaphoreCreateMutex();
    if(mutex==NULL) CRIT_ERROR("MProfile", "mutex creation error");

    reset_stroke_idx();
    stop_cond=false;

    cycle[0].direction=DIR_FORWARD;
    cycle[1].direction=DIR_BACKWARD;


    this->adjust_default_settings();
    change_flags=
        (1<<STP_CHNGEFLG_FREQ)|
        (1<<STP_CHNGEFLG_AMPL)|
        (1<<STP_CHNGEFLG_CENT);

    recalculate_cycle();
}

void movement_profile_t::adjust_default_settings()
{
    /*default values checking*/
    /*center and amplitude are codependent*/
    /*center is adjusted only on the limits*/
    /*amplitdude is adjusted based on limits and center*/
    if(center_mm<lower_limit_mm)
    {
        center_mm=lower_limit_mm+2.0f;
        #if DEBUG_MOV_OVERRIDE_MSG
        ESP_LOGW("MOV", "center override: %0.2f", center_mm);
        #endif
    }
    else if(center_mm>get_abs_upper_limit_mm())
    {
        center_mm=get_abs_upper_limit_mm()-2.0f;
        #if DEBUG_MOV_OVERRIDE_MSG
        ESP_LOGW("MOV", "center override: %0.2f", center_mm);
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


esp_err_t movement_profile_t::set_freq(float *val)
{
    if(*val>DYNAMIC_PARAM::MAX_FREQ_HZ || *val<DYNAMIC_PARAM::MIN_FREQ_HZ)
    {
        *val=frequency_hz;
        return ESP_FAIL;
    }
    frequency_hz=*val;
    change_flags|=(1<<STP_CHNGEFLG_FREQ);
    return ESP_OK;
}

esp_err_t movement_profile_t::set_ampl(float *val)
{
    if(*val>DYNAMIC_PARAM::MAX_AMPL_MM ||
    *val<DYNAMIC_PARAM::MIN_AMPL_MM ||
    (center_mm+*val/2)>get_abs_upper_limit_mm() ||
    (center_mm-*val/2)<lower_limit_mm)
    {
        *val=amplitude_mm;
        return ESP_FAIL;
    }
    amplitude_mm=*val;
    change_flags|=(1<<STP_CHNGEFLG_AMPL);
    return ESP_OK;
}

esp_err_t movement_profile_t::set_llim(float *val)
{
    if((center_mm-amplitude_mm/2)<*val || *val<0.0f)
    {
        *val=lower_limit_mm;
        return ESP_FAIL;
    }
    lower_limit_mm=*val;
    return ESP_OK;
}

esp_err_t movement_profile_t::set_ulim(float *val)
{
    if((screw_mm-*val)<(center_mm+amplitude_mm/2) || *val<0.0f)
    {
        *val=upper_limit_mm;
        return ESP_FAIL;
    }
    upper_limit_mm=*val;
    return ESP_OK;
}

esp_err_t movement_profile_t::set_center(float *val)
{
    if((*val+amplitude_mm/2)>get_abs_upper_limit_mm() ||
    (*val-amplitude_mm/2)<lower_limit_mm)
    {
        *val=center_mm;
        return ESP_FAIL;
    }
    center_mm=*val;
    change_flags|=(1<<STP_CHNGEFLG_CENT);
    return ESP_OK;
}

esp_err_t movement_profile_t::set_screw(float *val)
{
    // if(*val<0.0f || (*val-upper_limit_mm)<(center_mm+amplitude_mm/2))
    // {
    //     *val=screw_mm;
    //     return ESP_FAIL;
    // }
    screw_mm=*val;
    //adjust values
    return ESP_OK;
}





// bool movement_profile_t::crement_frequency_hz(bool incr)
// {
//     if(incr)//increment
//     {
//         if((frequency_hz+STP_OSC_FREQ_CREMENT_HZ)>STP_OSC_MAX_FREQ_HZ) return false;
//         else
//         {
//             frequency_hz+=STP_OSC_FREQ_CREMENT_HZ;
//             change_flags|=(1<<STP_CHNGEFLG_FREQ);
//             return true;
//         }
//     }
//     else//decrement
//     {
//         if((frequency_hz-STP_OSC_FREQ_CREMENT_HZ)<STP_OSC_MIN_FREQ_HZ) return false;
//         else
//         {
//             frequency_hz-=STP_OSC_FREQ_CREMENT_HZ;
//             change_flags|=(1<<STP_CHNGEFLG_FREQ);
//             return true;
//         }
//     }
// }

// bool movement_profile_t::crement_amplitude_mm(bool incr)
// {
//     if(incr)//increment
//     {
//         float new_amp=amplitude_mm+STP_OSC_AMPL_CREMENT_MM;
//         if(new_amp>STP_OSC_MAX_AMPL_MM ||
//         (center_mm+new_amp/2)>get_abs_upper_limit_mm() ||
//         (center_mm-new_amp/2)<lower_limit_mm) return false;
//         else
//         {
//             amplitude_mm+=STP_OSC_AMPL_CREMENT_MM;
//             change_flags|=(1<<STP_CHNGEFLG_AMPL);
//             return true;
//         }
//     }
//     else//decrement
//     {
//         if((amplitude_mm-STP_OSC_AMPL_CREMENT_MM)<STP_OSC_MIN_AMPL_MM) return false;
//         else
//         {
//             amplitude_mm-=STP_OSC_AMPL_CREMENT_MM;
//             change_flags|=(1<<STP_CHNGEFLG_AMPL);
//             return true;
//         }
//     }
// }

// bool movement_profile_t::crement_center_mm(bool incr)
// {
//     if(incr)//increment
//     {
//         if((center_mm+STP_OSC_CNTR_CREMENT_MM+amplitude_mm/2)>get_abs_upper_limit_mm()) return false;
//         else
//         {
//             center_mm+=STP_OSC_CNTR_CREMENT_MM;
//             change_flags|=(1<<STP_CHNGEFLG_CENT);
//             return true;
//         }
//     }
//     else//decrement
//     {
//         if((center_mm-STP_OSC_CNTR_CREMENT_MM-amplitude_mm/2)<lower_limit_mm) return false;
//         else
//         {
//             center_mm-=STP_OSC_CNTR_CREMENT_MM;
//             change_flags|=(1<<STP_CHNGEFLG_CENT);
//             return true;
//         }
//     }
// }

// bool movement_profile_t::crement_lower_limit_mm(bool incr)
// {
//     if(incr)//increment
//     {
//         if((center_mm-amplitude_mm/2)<(lower_limit_mm+STP_OSC_LLIM_CREMENT_MM)) return false;
//         else 
//         {
//             lower_limit_mm+=STP_OSC_LLIM_CREMENT_MM;
//             return true;
//         }
//     }
//     else//decrement
//     {
//         if((lower_limit_mm-STP_OSC_LLIM_CREMENT_MM)<0.0f) return false;
//         else
//         {
//             lower_limit_mm-=STP_OSC_LLIM_CREMENT_MM;
//             return true;
//         }
//     }
// }

// bool movement_profile_t::crement_upper_limit_mm(bool incr)
// {
//     if(incr)//increment
//     {
//         //this will be established via homing. for now hardcoded screw position
//         if((TABLE_SCREW_MM-upper_limit_mm-STP_OSC_ULIM_CREMENT_MM)<(center_mm+amplitude_mm/2)) return false;
//         else
//         {
//             upper_limit_mm+=STP_OSC_ULIM_CREMENT_MM;
//             return true;
//         }
//     }
//     else//decrement
//     {
//         if((upper_limit_mm-STP_OSC_ULIM_CREMENT_MM)<0.0f) return false;
//         else
//         {
//             upper_limit_mm-=STP_OSC_ULIM_CREMENT_MM;
//             return true;
//         }
//     }
// }

void movement_profile_t::recalculate_cycle()
{
    if(change_flags&(1<<STP_CHNGEFLG_FREQ))
    {
        cycle[0].total_time_us=(500000.0f/frequency_hz);
        cycle[1].total_time_us=cycle[0].total_time_us;

        cycle[0].errors_sign_num=0;
        cycle[1].errors_sign_num=0;

        change_flags&=~(1<<STP_CHNGEFLG_FREQ);
    }

    if(change_flags&(1<<STP_CHNGEFLG_AMPL))
    {
        cycle[0].abs_peak_enctck=(int32_t)((center_mm+(amplitude_mm/2.0f))*STP_ENCTCK_PER_MM);
        cycle[1].abs_peak_enctck=(int32_t)((center_mm-(amplitude_mm/2.0f))*STP_ENCTCK_PER_MM);
        cycle[0].steps_corr_static=0;
        cycle[1].steps_corr_static=0;

        change_flags&=~(1<<STP_CHNGEFLG_AMPL);
    }

    if(change_flags&(1<<STP_CHNGEFLG_CENT))
    {
        cycle[0].abs_peak_enctck=(int32_t)((center_mm+(amplitude_mm/2.0f))*STP_ENCTCK_PER_MM);
        cycle[1].abs_peak_enctck=(int32_t)((center_mm-(amplitude_mm/2.0f))*STP_ENCTCK_PER_MM);
        cycle[0].steps_corr_static=0;
        cycle[1].steps_corr_static=0;

        change_flags&=~(1<<STP_CHNGEFLG_CENT);
    }
}