#pragma once

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "driver/uart.h"
#include "button.h"
#include "i2cdev.h"

#include <cstdlib>
#define CRIT_ERROR(...)           \
    do                                          \
    {                                           \
        ESP_LOGE(__VA_ARGS__);      \
        exit(EXIT_FAILURE);                               \
    }while(0)                                   

extern QueueHandle_t log_queue;

#define DEBUG_GATHER_ENC_DATA   true
#define DEBUG_MOV_OVERRIDE_MSG  true
#define DEBUG_AS56_MISSING_FAIL false

/*GPIOS*/
#define STEP_GPIO   GPIO_NUM_5
#define DIR_GPIO    GPIO_NUM_4
#define MS1_GPIO    GPIO_NUM_15

#define TMC_RX_GPIO     GPIO_NUM_6
#define TMC_TX_GPIO     GPIO_NUM_7
#define TMC_EN_GPIO     GPIO_NUM_15
#define TMC_DIAG_GPIO   GPIO_NUM_16

#define TMC_ENABLED_LVL 0

/*TMC2209 driver*/
//https://www.analog.com/media/en/technical-documentation/data-sheets/tmc2209_datasheet_rev1.09.pdf
#define TMC_ADDR    0               //defined by MS1/MS2
#define TMC_PORT    UART_NUM_2
#define TMC_BAUD    115200
#define TMC_UART_RX_BUFSIZ  256
#define TMC_UART_TX_BUFSIZ  0

#define TMC_UART_WRITE_FRAME_SIZ    8
#define TMC_UART_READ_FRAME_SIZ     4
#define TMC_UART_REPLY_FRAME_SIZ    8 //reply+ potential echo


//(CS+1)/32*2.8A
//motor max is 1.7A
#define TMC_CURRENT_HOLD        8U //0.788A
#define TMC_CURRENT_RUN         12U //1.138A
#define TMC_HOLDDELAY           15U //0-15
#define TMC_REG_CHOPCONF_DEF    0x10000053            
#define TMC_MRES_INTERP256      1U //interpolate to 256 usteps on top of MRES

#define TMC_REG_GCONF       0x00
#define TMC_REG_IFCNT       0x02 //write counter
#define TMC_REG_DEBUG       0x06
#define TMC_REG_CURRENT     0x10
#define TMC_REG_CHOPCONF    0x6C

class tmc22_t
{
    uint8_t addr;
    uart_port_t port;

public:
    tmc22_t(uint8_t _addr, uart_port_t _port, gpio_num_t _rx_pin, gpio_num_t _tx_pin);
    
    /*Low-level functions. Use high-level unless necessary*/
    esp_err_t write_register(uint8_t reg, uint32_t data);
    esp_err_t read_register(uint8_t reg, uint32_t *data);

    esp_err_t configure();
    uint8_t get_addr() const {return addr;}

    private:
    uint32_t calc_ustep_config(uint16_t ustep);


    uint8_t calculate_CRC(const uint8_t *frame, uint8_t len);
    esp_err_t send_traffic(const uint8_t *frame, uint8_t len);
};

/*settings*/
#define TMC_CONFIRM_WRITE       true
#define TABLE_SCREW_MM          15.05f
#define USTEP_MULT              16

/*default values*/
#define STP_OSC_DEF_FREQ_HZ     0.5f //frequency
#define STP_OSC_DEF_AMPL_MM     2.0f //amplitude
#define STP_OSC_DEF_CNTR_MM     7.50f //center
#define STP_OSC_DEF_LLIM_MM     2.0f //lower limit
#define STP_OSC_DEF_ULIM_MM     2.0f //upper limit (distance from screw, not absoute value)

//min/max
#define STP_OSC_MIN_FREQ_HZ     0.25f
#define STP_OSC_MAX_FREQ_HZ     10.0f
#define STP_OSC_MIN_AMPL_MM     0.5f
#define STP_OSC_MAX_AMPL_MM     15.0f

//increemnting step values
#define STP_OSC_FREQ_CREMENT_HZ 0.25f
#define STP_OSC_AMPL_CREMENT_MM 0.5f
#define STP_OSC_CNTR_CREMENT_MM 0.5f
#define STP_OSC_LLIM_CREMENT_MM 0.5f
#define STP_OSC_ULIM_CREMENT_MM 0.5f


/*static values (dont touch)*/
#define TABLE_FULL_LEN_MM   25.0f
#define PINION_CIRC         47.123f
#define FULLSTEPS_PER_ROT   200
#define USTEPS_PER_MM       4.244f*USTEP_MULT

enum direction_t{DIR_FORWARD, DIR_BACKWARD};
struct stroke_t
{
    direction_t direction;
    uint32_t total_time_us;
    int32_t steps_corr_static;//tuned during many periods (I fron PI)
    int32_t abs_peak_enctck;

    int8_t errors_sign_num;//incr/decr for each period. if it reaches a threshold then incr/decr static correction
};

class movement_profile_t
{
    float frequency_hz;
    float amplitude_mm;//movent is between center +/- amp/2
    float center_mm;

    bool freq_change_flag;
    bool ampcenter_change_flag;

    float lower_limit_mm;
    float upper_limit_mm;

    SemaphoreHandle_t mutex;
    stroke_t cycle[2][2];
    bool stroke_idx;
    bool which_active;


    bool stop_cond;
    bool scheduled_switch;

    public:
    movement_profile_t(float _frequency, float _amplitude,
        float _center, float _lower_limit, float _upper_limit);

    /*gettery*/  
    SemaphoreHandle_t get_mutex() const {return mutex;}
    float get_frequency_hz() const {return frequency_hz;}
    float get_amplitude_mm() const {return amplitude_mm;}
    float get_center_mm() const {return center_mm;}
    float get_lower_limit_mm() const {return lower_limit_mm;}
    float get_upper_limit_mm() const {return upper_limit_mm;}
    float get_abs_upper_limit_mm() const {return TABLE_SCREW_MM-upper_limit_mm;}
    
    stroke_t* get_current_active_stroke() {return &(cycle[which_active][stroke_idx]);}
    stroke_t* get_active_stroke(bool _stroke_idx) {return &(cycle[which_active][stroke_idx]);}
    stroke_t* get_stroke(bool _stroke_idx, bool _which_active) {return &(cycle[_which_active][stroke_idx]);}

    bool get_stroke_idx() const {return stroke_idx;}
    bool get_which_active() const {return which_active;}
    bool get_stop_cond() const {return stop_cond;}
    bool get_scheduled_switch() const {return scheduled_switch;}

    /*settery*/
    bool crement_frequency_hz(bool incr);
    bool crement_amplitude_mm(bool incr);
    bool crement_center_mm(bool incr);
    bool crement_lower_limit_mm(bool incr);
    bool crement_upper_limit_mm(bool incr);
    void set_stop_cond(bool _cond){stop_cond=_cond;}


    void incr_stroke_idx(){stroke_idx=!stroke_idx;}
    void switch_stroke_buffers();
    void reset_stroke_idx() {stroke_idx=0;}
    void recalculate_cycle(bool _which);
    
    void adjust_default_settings();
    private:
};
extern movement_profile_t *global_move_profile;

uint32_t distance_to_uSteps(float distance_mm);
uint16_t frequency_to_step_time_us(float frequency_hz, uint32_t steps_per_period);

extern TaskHandle_t task_STEP_handle;
void task_stepper(void *args);
void stepper_init();

#define STP_NTCODE_START_OSC        0
#define STP_NTCODE_STOP_OSC         1
#define STP_NTCODE_ESTOP            2
#define STP_NTCODE_PICK_UP          3
#define STP_NTCODE_PUT_DOWN         4
#define STP_NTCODE_ENABLE           5
#define STP_NTCODE_DISABLE          6
#define STP_NTCODE_DEBUG            7
#define STP_NTCODE_MOVE_FINISHED    8

extern rmt_channel_handle_t rmt_tx;
extern rmt_tx_channel_config_t rmt_cfg;
extern rmt_encoder_handle_t copy_encoder;
extern rmt_copy_encoder_config_t copy_encoder_config;

extern rmt_symbol_word_t single_step;
enum stepper_state_t {
    IDLE, 
    OSCILATING, 
    OSC_START,
    POSITIONING,
    PARKING,
    PARKED};

#define STP_ENCTCK_PER_MM       86.921f
#define STP_MM_PER_ENCTCK       0.0115f
#define STP_ENCTCK_PER_ROT      4096.0f
#define STP_ENCTCK_PER_USTEP    (20.48f/USTEP_MULT) //for 16ustep this is 1.28f
#define STP_MAX_STROKE_STEPS    3200 //arbitrary

#define STP_CORR_HIST_ENCTCK    5
#define STP_CORR_USTEPS         5
#define STP_CORR_MAX_USTEPS     50

#define STP_OSC_CORRSTA_MAX_STEPS       50
#define STP_OSC_CORRSTA_THR_STEPS       5
#define STP_OSC_CORRSTA_THR_PERIODS     5
#define STP_OSC_CORRSTA_CRMNT_STEPS     5

#define STP_MOVETO_CORR_MAX_RETRY           3
#define STP_MOVETO_CORR_POS_TOLERNACE_MM    0.05f
#define STP_MOVETO_DEF_SPEED_MMPSEC         5.0f
#define STP_MOVETO_CORR_RETVAL_CONTINUE     3
class stepper_t

{
    SemaphoreHandle_t mutex;
    stepper_state_t state;
    tmc22_t *tmc_driver;
    bool enabled;
    movement_profile_t *move_profile;
    i2c_dev_t* enc;

    int32_t absolute_enctck;
    uint16_t last_raw_enctck;

    //move_to correction vars
    int32_t moveto_corr_dest_enctck;
    uint8_t moveto_corr_retry_cntr;
    uint16_t moveto_corr_last_step_time;

    rmt_symbol_word_t stroke_buffer[STP_MAX_STROKE_STEPS]; //holds the acceleration ramp
    rmt_symbol_word_t stroke_steady;
public:
    stepper_t(movement_profile_t *_move_profile, i2c_dev_t* _enc);
    
    //high level commands
    void pick_up();
    void put_down();
    void start_oscillations();
    void stop_oscillations();
    void continue_osc();

    //high level commands
    esp_err_t move(float distance, direction_t direction, uint32_t total_time_us, uint16_t* last_step_time=nullptr);
    esp_err_t move_to(float destination_mm, float speed_mmpsec=STP_MOVETO_DEF_SPEED_MMPSEC);
    void set_enabled(bool enabled);
    void set_direction(direction_t direction);
    void set_idle_state() {state=IDLE;}
    void set_state(stepper_state_t _state) {state=_state;}
    uint8_t correct_move_to();

    //gettery
    bool get_enabled() const {return enabled;}
    SemaphoreHandle_t get_mutex() const {return mutex;}
    stepper_state_t get_state() const {return state;}

    void reset_aboslute_pos_accumulator();

    esp_err_t update_absolute_position_enctck();
    float get_current_pos_mm() const {return (float)absolute_enctck*STP_MM_PER_ENCTCK;}
    int32_t get_absolute_enctck() const {return absolute_enctck;}
    uint16_t get_last_raw_enctck() const {return last_raw_enctck;}

private:
    float enc_pos_to_distance(uint16_t start_enc, uint16_t stop_enc);//?

    esp_err_t execute_move(uint32_t steps, direction_t direction, uint32_t total_time_us, uint16_t* last_step_time=nullptr);
};
extern stepper_t *stepper;

/*interface*/

#define INT_SW_P_PIN    GPIO_NUM_12
#define INT_SW_O_PIN    GPIO_NUM_11
#define INT_SW_N_PIN    GPIO_NUM_10

extern TaskHandle_t task_INT_handle;
void task_interface(void*args);
void interface_init();

#define INT_SW_P_NTCODE_CLICK   0
#define INT_SW_P_NTCODE_PRESS   1
#define INT_SW_O_NTCODE_CLICK   2
#define INT_SW_O_NTCODE_PRESS   3
#define INT_SW_N_NTCODE_CLICK   4
#define INT_SW_N_NTCODE_PRESS   5

typedef void (*menu_action_t)(void);

typedef struct{
    const char *title;
    menu_action_t p_click_handler;
    menu_action_t o_click_handler;
    menu_action_t n_click_handler;
    menu_action_t on_select;
}menu_entry_t;

extern const menu_entry_t menu[];


/*AS5600 Encoder*/
#define ENC_ADDR        0x36
#define ENC_I2C_PORT    I2C_NUM_0
#define I2C0_SDA        GPIO_NUM_13
#define I2C0_SCL        GPIO_NUM_14
esp_err_t as56_init_dev(i2c_dev_t *dev, uint8_t addr, i2c_port_t port, gpio_num_t SDA_pin, gpio_num_t SCL_pin);


/*
bit 5 - 1 magnet detected
bit 4 - 1 magnet too weak
bit 3 - 1 magnet too strong

*status is 0xff on error
*/
esp_err_t as56_get_status(i2c_dev_t *dev, uint8_t* status);
#define AS5600_REG_STATUS       0x0B

enum as56_SF_t{SF16, SF8, SF4, SF2};//higher number = lower jitter = longer latency
esp_err_t as56_set_SF(i2c_dev_t *dev, as56_SF_t SF_settings);
#define AS5600_REG_CONFIG       0x07//MSB, LSB is 0x08

/*
gets the measured value of the engle in 0-4092 ticks (raw 12-bit value)
raw_angle_ticks is 0xffff on error
*/
esp_err_t as56_get_raw_angle(i2c_dev_t *dev, uint16_t* raw_angle_ticks);
#define AS5600_REG_RAW_ANGLE    0x0C//MSB, LSB is 0x0D

esp_err_t encoder_init();
extern i2c_dev_t *enc_dev;
extern as56_SF_t enc_sf;

