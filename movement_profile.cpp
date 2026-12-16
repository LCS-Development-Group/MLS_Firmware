#include "header.h"
movement_profile_t *global_move_profile;

movement_profile_t::movement_profile_t(float _frequency, float _amplitude,
float _center, float _lower_limit, float _upper_limit)
:frequency_hz(_frequency), amplitude_mm(_amplitude), center_mm(_center), 
lower_limit_mm(_lower_limit), upper_limit_mm(_upper_limit)
{
    screw_mm=STATIC_PARAM::TABLE_FULL_LEN_MM;

    mutex=xSemaphoreCreateMutex();
    configASSERT(mutex!=NULL);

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
    if(center_mm<lower_limit_mm)
    {
        center_mm=lower_limit_mm;
        #if DEBUG_MOV_OVERRIDE_MSG
        ESP_LOGW("MOV", "center override: %0.2f", center_mm);
        #endif
    }
    else if(center_mm>get_abs_upper_limit_mm())
    {
        center_mm=get_abs_upper_limit_mm();
        #if DEBUG_MOV_OVERRIDE_MSG
        ESP_LOGW("MOV", "center override: %0.2f", center_mm);
        #endif
    }

    if((center_mm-amplitude_mm/2)<lower_limit_mm)
    {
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
    if(amplitude_mm<0.0f) amplitude_mm=0.0f;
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
    if(*val<0.0f || *val>STATIC_PARAM::TABLE_FULL_LEN_MM)
    {
        *val=screw_mm;
        return ESP_FAIL;
    }
    screw_mm=*val;
    this->adjust_default_settings();
    change_flags|=
        (1<<STP_CHNGEFLG_AMPL)|
        (1<<STP_CHNGEFLG_CENT);
    recalculate_cycle();
    return ESP_OK;
}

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
        cycle[0].abs_peak_enctck=(int32_t)((center_mm+(amplitude_mm/2.0f))*STATIC_PARAM::ENCTCK_PER_MM);
        cycle[1].abs_peak_enctck=(int32_t)((center_mm-(amplitude_mm/2.0f))*STATIC_PARAM::ENCTCK_PER_MM);
        cycle[0].steps_corr_static=0;
        cycle[1].steps_corr_static=0;

        change_flags&=~(1<<STP_CHNGEFLG_AMPL);
    }

    if(change_flags&(1<<STP_CHNGEFLG_CENT))
    {
        cycle[0].abs_peak_enctck=(int32_t)((center_mm+(amplitude_mm/2.0f))*STATIC_PARAM::ENCTCK_PER_MM);
        cycle[1].abs_peak_enctck=(int32_t)((center_mm-(amplitude_mm/2.0f))*STATIC_PARAM::ENCTCK_PER_MM);
        cycle[0].steps_corr_static=0;
        cycle[1].steps_corr_static=0;

        change_flags&=~(1<<STP_CHNGEFLG_CENT);
    }
}