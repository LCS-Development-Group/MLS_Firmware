#include "header.h"
button_t sw_p={}, sw_o={}, sw_n={};
void sw_cb(button_t *btn, button_state_t state);

uint8_t option_id=0;
bool debug_osc_enabled=false;

void task_interface(void *args)
{
    uint32_t ntcode=0xffff;

    printf("\n[Option: %s]\n", menu[option_id].title);
    if(menu[option_id].on_select!=NULL) menu[option_id].on_select();

    while(true)
    {
        xTaskNotifyWaitIndexed(0, 0x00, 0xff, &ntcode, portMAX_DELAY);
        switch(ntcode)
        {
        case INT_SW_P_NTCODE_CLICK:
            if(menu[option_id].p_click_handler!=NULL) menu[option_id].p_click_handler();
            break;

        case INT_SW_P_NTCODE_PRESS:
            if(menu[option_id+1].title[0]!='\0') 
            {
                option_id++;
                printf("\n\n\n[Option: %s]\n", menu[option_id].title);
                if(menu[option_id].on_select!=NULL) menu[option_id].on_select();
            }
            break;
            
        case INT_SW_O_NTCODE_CLICK:
            if(menu[option_id].o_click_handler!=NULL) menu[option_id].o_click_handler();
            break;
            
        case INT_SW_O_NTCODE_PRESS:
            xTaskNotifyIndexed(task_STEP_handle, 0, STP_NTCODE_DISABLE, eSetValueWithoutOverwrite);
            printf("\n<Emergency Driver Disable>\n");
            break;
            
        case INT_SW_N_NTCODE_CLICK:
            if(menu[option_id].n_click_handler!=NULL) menu[option_id].n_click_handler();
            break;
            
        case INT_SW_N_NTCODE_PRESS:
            if(option_id>0) 
            {
                option_id--;
                printf("\n\n\n[Option: %s]\n", menu[option_id].title);
                if(menu[option_id].on_select!=NULL) menu[option_id].on_select();
            }
            break;
            
        default:
            break;
        }
    }
}

void crement_ampl(bool inc)
{
    if(inc)
    {
        if(global_osc_profile.amplitude<(STP_OSC_MAX_AMPL_MM-0.01f))
        {
            xSemaphoreTake(global_osc_profile.mutex, portMAX_DELAY);
            global_osc_profile.amplitude+=STP_OSC_AMPL_CREMENT_MM;
            global_osc_profile.scheduled_update=true;
            xSemaphoreGive(global_osc_profile.mutex);

            xTaskNotifyIndexed(task_STEP_handle, 0, STP_NTCODE_UPDATE_OSC, eSetValueWithoutOverwrite);
            printf("A=%0.2f mm\n", global_osc_profile.amplitude);
        }
        else printf("Upper limit reached (%0.2f mm)\n", STP_OSC_MAX_AMPL_MM);
    }
    else
    {
        if(global_osc_profile.amplitude>(STP_OSC_MIN_AMPL_MM+0.01f))
        {
            xSemaphoreTake(global_osc_profile.mutex, portMAX_DELAY);
            global_osc_profile.amplitude-=STP_OSC_AMPL_CREMENT_MM;
            global_osc_profile.scheduled_update=true;
            xSemaphoreGive(global_osc_profile.mutex);

            xTaskNotifyIndexed(task_STEP_handle, 0, STP_NTCODE_UPDATE_OSC, eSetValueWithoutOverwrite);
            printf("A=%0.2f mm\n", global_osc_profile.amplitude);
        }
        else printf("Lower limit reached (%0.2f mm)\n", STP_OSC_MIN_AMPL_MM);
    }
}
void incr_ampl(){crement_ampl(true);}
void decr_ampl(){crement_ampl(false);}
void print_ampl()
{
    xSemaphoreTake(global_osc_profile.mutex, portMAX_DELAY);
    printf("A=%0.2f mm\n", global_osc_profile.amplitude);
    xSemaphoreGive(global_osc_profile.mutex);
}

void crement_freq(bool inc)
{
    if(inc)
    {
        if(global_osc_profile.frequency<(STP_OSC_MAX_FREQ_HZ-0.01f))
        {
            xSemaphoreTake(global_osc_profile.mutex, portMAX_DELAY);
            global_osc_profile.frequency+=STP_OSC_FREQ_CREMENT_HZ;
            global_osc_profile.scheduled_update=true;
            xSemaphoreGive(global_osc_profile.mutex);

            xTaskNotifyIndexed(task_STEP_handle, 0, STP_NTCODE_UPDATE_OSC, eSetValueWithoutOverwrite);
            printf("f=%0.2f Hz\n", global_osc_profile.frequency);
        }
        else printf("Upper limit reached (%0.2f Hz)\n", STP_OSC_MAX_FREQ_HZ);
    }
    else
    {
        if(global_osc_profile.frequency>(STP_OSC_MIN_FREQ_HZ+0.01f))
        {
            xSemaphoreTake(global_osc_profile.mutex, portMAX_DELAY);
            global_osc_profile.frequency-=STP_OSC_FREQ_CREMENT_HZ;
            global_osc_profile.scheduled_update=true;
            xSemaphoreGive(global_osc_profile.mutex);

            xTaskNotifyIndexed(task_STEP_handle, 0, STP_NTCODE_UPDATE_OSC, eSetValueWithoutOverwrite);
            printf("f=%0.2f Hz\n", global_osc_profile.frequency);
        }
        else printf("Lower limit reached (%0.2f Hz)\n", STP_OSC_MIN_FREQ_HZ);
    }
}
void incr_freq(){crement_freq(true);}
void decr_freq(){crement_freq(false);}
void print_freq()
{
    xSemaphoreTake(global_osc_profile.mutex, portMAX_DELAY);
    printf("f=%0.2f Hz\n", global_osc_profile.frequency);
    xSemaphoreGive(global_osc_profile.mutex);
}


void toggle_driver()
{
    if(stepper->get_enabled())
    {
        xTaskNotifyIndexed(task_STEP_handle, 0, STP_NTCODE_DISABLE, eSetValueWithoutOverwrite);
        printf("Stepper Disabled\n");
    }
    else
    {
        xTaskNotifyIndexed(task_STEP_handle, 0, STP_NTCODE_ENABLE, eSetValueWithoutOverwrite);
        printf("Stepper Enabled\n");
    }
}

void toggle_osc()
{
    if(debug_osc_enabled)
    {
        printf("Oscilations Stopped\n");
        debug_osc_enabled=false;
        xTaskNotifyIndexed(task_STEP_handle, 0, STP_NTCODE_STOP_OSC, eSetValueWithoutOverwrite);
    }
    else
    {//enable
        if(stepper->get_safe_to_osc())
        {
            debug_osc_enabled=true;
            xTaskNotifyIndexed(task_STEP_handle, 0, STP_NTCODE_START_OSC, eSetValueWithoutOverwrite);
            printf("Oscilations Started with (f=%0.2f Hz, A=%0.2f mm)\n", global_osc_profile.frequency, global_osc_profile.amplitude);
        }
        else
        {
            printf("Unsafe status - move from start\n");
        }
    }
}
void toggle_pickup()
{
    xSemaphoreTake(stepper->get_mutex(), portMAX_DELAY);
    if(stepper->get_safe_to_osc())
    {
        xTaskNotifyIndexed(task_STEP_handle, 0, STP_NTCODE_MOVE_TO_START, eSetValueWithoutOverwrite);
        printf("Putting back the table\n");
    }
    else
    {
        xTaskNotifyIndexed(task_STEP_handle, 0, STP_NTCODE_MOVE_TO_OSC, eSetValueWithoutOverwrite);
        printf("Picking up the table\n");
    }
    xSemaphoreGive(stepper->get_mutex());
}

const menu_entry_t menu[]=
{
    {"Toggle driver",       NULL,       toggle_driver,  NULL,       NULL},
    {"Pick up/put back",   NULL,       toggle_pickup,  NULL,       NULL},
    {"Toggle oscilations",  NULL,       toggle_osc,     NULL,       NULL},
    {"Change frequency",    incr_freq,  print_freq,     decr_freq,  print_freq},
    {"Change amplitude",    incr_ampl,  print_ampl,     decr_ampl,  print_ampl},
    {"\0",                  NULL,       NULL,           NULL,       NULL,}
};

void interface_init()
{
    sw_p.gpio=INT_SW_P_PIN;
    sw_p.pressed_level=0;
    sw_p.internal_pull=true;
    sw_p.autorepeat=false;
    sw_p.callback=sw_cb;
    sw_p.ctx=(void*)INT_SW_P_PIN;
    ESP_ERROR_CHECK(button_init(&sw_p));

    sw_o.gpio=INT_SW_O_PIN;
    sw_o.pressed_level=0;
    sw_o.internal_pull=true;
    sw_o.autorepeat=false;
    sw_o.callback=sw_cb;
    sw_o.ctx=(void*)INT_SW_O_PIN;
    ESP_ERROR_CHECK(button_init(&sw_o));

    sw_n.gpio=INT_SW_N_PIN;
    sw_n.pressed_level=0;
    sw_n.internal_pull=true;
    sw_n.autorepeat=false;
    sw_n.callback=sw_cb;
    sw_n.ctx=(void*)INT_SW_N_PIN;
    ESP_ERROR_CHECK(button_init(&sw_n));
}

void sw_cb(button_t *btn, button_state_t state)
{
    uint32_t sendval=0x00;
    uint32_t button=(uint32_t)btn->ctx;

    if(state==BUTTON_CLICKED) 
    {
        switch(button)
        {
        case INT_SW_P_PIN: sendval=INT_SW_P_NTCODE_CLICK; break;
        case INT_SW_O_PIN: sendval=INT_SW_O_NTCODE_CLICK; break;
        case INT_SW_N_PIN: sendval=INT_SW_N_NTCODE_CLICK; break;
        default: break;
        }
    }
    else 
    {
        if(state==BUTTON_PRESSED_LONG)
        {
            switch(button)
            {
            case INT_SW_P_PIN: sendval=INT_SW_P_NTCODE_PRESS; break;
            case INT_SW_O_PIN: sendval=INT_SW_O_NTCODE_PRESS; break;
            case INT_SW_N_PIN: sendval=INT_SW_N_NTCODE_PRESS; break;
            default: break;
            }
        }
        else return;
    }
    xTaskNotifyIndexed(task_INT_handle, 0, sendval, eSetValueWithoutOverwrite);
}