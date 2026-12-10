// #include "header.h"
// button_t sw_p={}, sw_o={}, sw_n={};
// void sw_cb(button_t *btn, button_state_t state);

// uint8_t option_id=1;

// void task_interface(void *args)
// {
//     uint32_t ntcode=0xffff;

//     printf("\n[Option: %s]\n", menu[option_id].title);
//     if(menu[option_id].on_select!=nullptr) menu[option_id].on_select();

//     while(true)
//     {
//         xTaskNotifyWaitIndexed(0, 0x00, 0xff, &ntcode, portMAX_DELAY);
//         switch(ntcode)
//         {
//         case INT_SW_P_NTCODE_CLICK:
//             if(menu[option_id].p_click_handler!=nullptr) menu[option_id].p_click_handler();
//             break;

//         case INT_SW_P_NTCODE_PRESS:
//             if(menu[option_id+1].title[0]!='\0') 
//             {
//                 option_id++;
//                 printf("\n\n\n[Option: %s]\n", menu[option_id].title);
//                 if(menu[option_id].on_select!=nullptr) menu[option_id].on_select();
//             }
//             break;
            
//         case INT_SW_O_NTCODE_CLICK:
//             if(menu[option_id].o_click_handler!=nullptr) menu[option_id].o_click_handler();
//             break;
            
//         case INT_SW_O_NTCODE_PRESS:
//             xTaskNotifyIndexed(task_STEP_handle, 0, STP_NTCODE_ESTOP, eSetValueWithoutOverwrite);
//             printf("\n<ESTOP>\n");
//             break;
            
//         case INT_SW_N_NTCODE_CLICK:
//             if(menu[option_id].n_click_handler!=nullptr) menu[option_id].n_click_handler();
//             break;
            
//         case INT_SW_N_NTCODE_PRESS:
//             if(option_id>0) 
//             {
//                 option_id--;
//                 printf("\n\n\n[Option: %s]\n", menu[option_id].title);
//                 if(menu[option_id].on_select!=nullptr) menu[option_id].on_select();
//             }
//             break;
            
//         default:
//             break;
//         }
//     }
// }

// void toggle_driver()
// {
//     if(stepper->get_enabled())
//     {
//         xTaskNotifyIndexed(task_STEP_handle, 0, STP_NTCODE_DISABLE, eSetValueWithoutOverwrite);
//         printf("Stepper Disabled\n");
//     }
//     else
//     {
//         xTaskNotifyIndexed(task_STEP_handle, 0, STP_NTCODE_ENABLE, eSetValueWithoutOverwrite);
//         printf("Stepper Enabled\n");
//     }
// }

// void toggle_osc()
// {
//     xSemaphoreTake(stepper->get_mutex(), portMAX_DELAY);
//     stepper_state_t state=stepper->get_state();
//     xSemaphoreGive(stepper->get_mutex());
    
//     if(state==stepper_state_t::IDLE)
//     {
//         xTaskNotifyIndexed(task_STEP_handle, 0, STP_NTCODE_START_OSC, eSetValueWithoutOverwrite);
//         xSemaphoreTake(global_move_profile->get_mutex(), portMAX_DELAY);
//         printf("Oscilations started with f=%0.2f Hz, A=%0.2f mm centered at %0.2f mm\n", 
//                 global_move_profile->get_frequency_hz(),
//                 global_move_profile->get_amplitude_mm(),
//                 global_move_profile->get_center_mm());
//         xSemaphoreGive(global_move_profile->get_mutex());
//     }
//     else 
//     {
//         if(state==stepper_state_t::OSCILATING)
//         {
//             xTaskNotifyIndexed(task_STEP_handle, 0, STP_NTCODE_STOP_OSC, eSetValueWithoutOverwrite);
//             printf("Oscilations stopped\n");
//         }
//         else printf("Non-compatible state\n");
//     }
// }

// void toggle_pickup()
// {
//     xSemaphoreTake(stepper->get_mutex(), portMAX_DELAY);
//     stepper_state_t state=stepper->get_state();
//     if(state==stepper_state_t::IDLE)
//     {
//         xTaskNotifyIndexed(task_STEP_handle, 0, STP_NTCODE_PUT_DOWN, eSetValueWithoutOverwrite);
//         printf("Putting back the table\n");
//     }
//     else
//     {
//         if(state==stepper_state_t::PARKED)
//         {
//             xTaskNotifyIndexed(task_STEP_handle, 0, STP_NTCODE_PICK_UP, eSetValueWithoutOverwrite);
//             printf("Picking up the table\n");
//         }
//     }
//     xSemaphoreGive(stepper->get_mutex());
// }

// bool generic_crement(bool inc, const char* name, bool (movement_profile_t::*func)(bool))
// {
//     xSemaphoreTake(global_move_profile->get_mutex(), portMAX_DELAY);
//     bool result=(global_move_profile->*(func))(inc);
//     xSemaphoreGive(global_move_profile->get_mutex());

//     if(!result) 
//     {
//         if(inc) printf("could not increment %s\n", name);
//         else    printf("could not decrement %s\n", name);
//     }
//     return result;
// }
// void generic_print(const char* msg, float (movement_profile_t::*func)(void) const)
// {
//     xSemaphoreTake(global_move_profile->get_mutex(), portMAX_DELAY);
//     float val=(global_move_profile->*(func))();
//     xSemaphoreGive(global_move_profile->get_mutex());
//     printf(msg, (double)val);
// }


// const menu_entry_t menu[]=
// {
//     {"Toggle driver",       nullptr,   toggle_driver,  nullptr,   nullptr},
//     {"Pick up/put back",    nullptr,   toggle_pickup,  nullptr,   nullptr},
//     {"Toggle oscillations",  nullptr,   toggle_osc,     nullptr,   nullptr},
//     {"Change frequency",    
//         [](){if(generic_crement(true, "frequency", &movement_profile_t::crement_frequency_hz))
//                 generic_print("f=%.2f Hz\n", &movement_profile_t::get_frequency_hz);},       
//         nullptr,
//         [](){if(generic_crement(false, "frequency", &movement_profile_t::crement_frequency_hz))
//                 generic_print("f=%.2f Hz\n", &movement_profile_t::get_frequency_hz);},
//         [](){generic_print("f=%.2f Hz\n", &movement_profile_t::get_frequency_hz);}},
//     {"Change amplitude",    
//         [](){if(generic_crement(true, "amplitude", &movement_profile_t::crement_amplitude_mm))
//                 generic_print("A=%.2f mm\n", &movement_profile_t::get_amplitude_mm);},       
//         nullptr,
//         [](){if(generic_crement(false, "amplitude", &movement_profile_t::crement_amplitude_mm))
//                 generic_print("A=%.2f mm\n", &movement_profile_t::get_amplitude_mm);},
//         [](){generic_print("A=%.2f mm\n", &movement_profile_t::get_amplitude_mm);}},

//     {"Change center",    
//         [](){if(generic_crement(true, "center", &movement_profile_t::crement_center_mm))
//                 generic_print("C=%.2f mm\n", &movement_profile_t::get_center_mm);},       
//         nullptr,
//         [](){if(generic_crement(false, "center", &movement_profile_t::crement_center_mm))
//                 generic_print("C=%.2f mm\n", &movement_profile_t::get_center_mm);},
//         [](){generic_print("C=%.2f mm\n", &movement_profile_t::get_center_mm);}},
//     {"Change lower limit",    
//         [](){if(generic_crement(true, "lower limit", &movement_profile_t::crement_lower_limit_mm))
//                 generic_print("LL=%.2f mm\n", &movement_profile_t::get_lower_limit_mm);},       
//         nullptr,
//         [](){if(generic_crement(false, "lower limit", &movement_profile_t::crement_lower_limit_mm))
//                 generic_print("LL=%.2f mm\n", &movement_profile_t::get_lower_limit_mm);},
//         [](){generic_print("LL=%.2f mm\n", &movement_profile_t::get_lower_limit_mm);}},
//     {"Change upper limit",    
//         [](){if(generic_crement(true, "upper limit", &movement_profile_t::crement_upper_limit_mm))
//                 generic_print("UL=%.2f mm\n", &movement_profile_t::get_upper_limit_mm);},       
//         nullptr,
//         [](){if(generic_crement(false, "upper limit", &movement_profile_t::crement_upper_limit_mm))
//                 generic_print("UL=%.2f mm\n", &movement_profile_t::get_upper_limit_mm);},
//         [](){generic_print("UL=%.2f mm\n", &movement_profile_t::get_upper_limit_mm);}},
//     {"\0", nullptr, nullptr, nullptr, nullptr,}//end of list marker
// };

// void interface_init()
// {
//     sw_p.gpio=INT_SW_P_PIN;
//     sw_p.pressed_level=0;
//     sw_p.internal_pull=true;
//     sw_p.autorepeat=false;
//     sw_p.callback=sw_cb;
//     sw_p.ctx=(void*)INT_SW_P_PIN;
//     ESP_ERROR_CHECK(button_init(&sw_p));

//     sw_o.gpio=INT_SW_O_PIN;
//     sw_o.pressed_level=0;
//     sw_o.internal_pull=true;
//     sw_o.autorepeat=false;
//     sw_o.callback=sw_cb;
//     sw_o.ctx=(void*)INT_SW_O_PIN;
//     ESP_ERROR_CHECK(button_init(&sw_o));

//     sw_n.gpio=INT_SW_N_PIN;
//     sw_n.pressed_level=0;
//     sw_n.internal_pull=true;
//     sw_n.autorepeat=false;
//     sw_n.callback=sw_cb;
//     sw_n.ctx=(void*)INT_SW_N_PIN;
//     ESP_ERROR_CHECK(button_init(&sw_n));
// }

// void sw_cb(button_t *btn, button_state_t state)
// {
//     uint32_t sendval=0x00;
//     uint32_t button=(uint32_t)btn->ctx;

//     if(state==BUTTON_CLICKED) 
//     {
//         switch(button)
//         {
//         case INT_SW_P_PIN: sendval=INT_SW_P_NTCODE_CLICK; break;
//         case INT_SW_O_PIN: sendval=INT_SW_O_NTCODE_CLICK; break;
//         case INT_SW_N_PIN: sendval=INT_SW_N_NTCODE_CLICK; break;
//         default: break;
//         }
//     }
//     else 
//     {
//         if(state==BUTTON_PRESSED_LONG)
//         {
//             switch(button)
//             {
//             case INT_SW_P_PIN: sendval=INT_SW_P_NTCODE_PRESS; break;
//             case INT_SW_O_PIN: sendval=INT_SW_O_NTCODE_PRESS; break;
//             case INT_SW_N_PIN: sendval=INT_SW_N_NTCODE_PRESS; break;
//             default: break;
//             }
//         }
//         else return;
//     }
//     xTaskNotifyIndexed(task_INT_handle, 0, sendval, eSetValueWithoutOverwrite);
// }