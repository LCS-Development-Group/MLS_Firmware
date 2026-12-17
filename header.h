#pragma once

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "driver/uart.h"
#include "i2cdev.h"
#include "com_protocol.h"

#include <cstdlib>
#define CRIT_ERROR(...)           \
    do                                          \
    {                                           \
        ESP_LOGE(__VA_ARGS__);      \
        exit(EXIT_FAILURE);                               \
    }while(0)           
    
#define CRIT_HALT(...)           \
    do                                          \
    {                                           \
        ESP_LOGE(__VA_ARGS__);      \
        vTaskDelay(portMAX_DELAY);                              \
    }while(0)       

extern TaskHandle_t task_STP_handle;
extern QueueHandle_t task_STP_queue;

extern QueueHandle_t log_queue;
extern TaskHandle_t task_LOG_handle;

extern TaskHandle_t task_COM_handle;
extern QueueHandle_t task_COM_queue;

#define DEBUG_GATHER_ENC_DATA       false
#define DEBUG_MOV_OVERRIDE_MSG      false
#define DEBUG_AS56_MISSING_FAIL     false
#define DEBUG_TMC22_MISSING_FAIL    false
#define SETTING_MOTOR_REVERSE       false
#define DEBUG_TMC_SG_MONITOR        false

/*TMC2209 stepper motor driver*/
//https://www.analog.com/media/en/technical-documentation/data-sheets/tmc2209_datasheet_rev1.09.pdf

namespace TMC
{
    namespace GPIOS
    {
        constexpr gpio_num_t STEP   =GPIO_NUM_16;
        constexpr gpio_num_t DIR    =GPIO_NUM_15;
        constexpr gpio_num_t RX     =GPIO_NUM_17;
        constexpr gpio_num_t TX     =GPIO_NUM_18;
        constexpr gpio_num_t EN     =GPIO_NUM_34;
        constexpr gpio_num_t DIAG   =GPIO_NUM_35;
        constexpr uint8_t ENABLED_LVL=0;
    };
    namespace UART
    {
        constexpr uint8_t ADDR      =0;//defined by MS1/MS2
        constexpr uart_port_t PORT  =UART_NUM_2;
        constexpr uint32_t BAUD     =115200;

        constexpr uint16_t RX_BUFSIZ    =256;
        constexpr uint16_t TX_BUFSIZ    =0;

        constexpr uint8_t WRITE_FRAME_SIZ   =8;
        constexpr uint8_t READ_FRAME_SIZ    =4;//reply+ potential echo
        constexpr uint8_t REPLY_FRAME_SIZ   =8;
    };
    namespace SETTINGS
    {
        constexpr uint32_t HOLDDELAY            =15U; //0-15
        constexpr uint32_t CHOPCONF_DEF         =0x10000053;            
        constexpr uint32_t MRES_INTERP256       =1U; //interpolate to 256 usteps on top of MRES

        namespace NORMAL
        {
            constexpr uint32_t CURRENT_HOLD         =8U; //0.788A
            constexpr uint32_t CURRENT_RUN          =12U; //1.138A
            constexpr uint32_t TCOOLTHRS            =0U;
            constexpr uint32_t SGTHRS               =0U;
        };
        namespace CALIB
        {
            constexpr uint32_t CURRENT_HOLD         =8U;
            constexpr uint32_t CURRENT_RUN          =14U;
            constexpr uint32_t TCOOLTHRS            =4000U;
            constexpr uint32_t SGTHRS               =15U;
        };
    };
    namespace REG
    {
        constexpr uint8_t GCONF     =0x00;
        constexpr uint8_t IFCNT     =0x02; //write counter
        constexpr uint8_t DEBUG     =0x06;
        constexpr uint8_t CURRENT   =0x10;
        constexpr uint8_t TSTEP     =0x12;
        constexpr uint8_t TPWMTHRS  =0x13;
        constexpr uint8_t TCOOLTHRS =0x14;
        constexpr uint8_t SGTHRS    =0x40;
        constexpr uint8_t SG_RESULT =0x41;
        constexpr uint8_t CHOPCONF  =0x6C;
    };
};
#define TMC_CONFIRM_WRITE true 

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
    esp_err_t set_normal_param();
    esp_err_t set_calibration_param();
    esp_err_t benchtest_read_sg_result(uint16_t *sg_result);//bench
    esp_err_t benchtest_read_tstep(uint32_t *tstep);//bench
    uint8_t get_addr() const {return addr;}

    private:
    esp_err_t set_current(uint32_t ihold, uint32_t irun, uint32_t iholddelay);
    uint32_t calc_ustep_config(uint16_t ustep);


    uint8_t calculate_CRC(const uint8_t *frame, uint8_t len);
    esp_err_t send_traffic(const uint8_t *frame, uint8_t len);
};

/*==============================================================================================*/
/* MOVEMENT                                                                                     */
/*==============================================================================================*/

/*static values (dont touch)*/
namespace STATIC_PARAM
{
    constexpr uint8_t USTEP_MULT        =16;
    constexpr float HARDSTOP_OFFSET_MM  =1.8f;//hardstop is further than the end of the screw
    constexpr float TABLE_FULL_LEN_MM   =25.0f+STATIC_PARAM::HARDSTOP_OFFSET_MM;
    constexpr float PINION_CIRC         =47.123f;
    constexpr uint8_t FULLSTEPS_PER_ROT =200;
    constexpr float USTEPS_PER_MM       =4.244f*USTEP_MULT;

    constexpr float ENCTCK_PER_MM           =86.921f;
    constexpr float MM_PER_ENCTCK           =0.0115f;
    constexpr float ENCTCK_PER_USTEP        =(20.48f/STATIC_PARAM::USTEP_MULT); //for 16ustep this is 1.28f
};

namespace DYNAMIC_PARAM
{
    constexpr float MIN_FREQ_HZ=0.25f; 
    constexpr float MAX_FREQ_HZ=10.0f; 
    constexpr float DEF_FREQ_HZ=0.5f;

    constexpr float MIN_AMPL_MM=0.5f; 
    constexpr float MAX_AMPL_MM=15.0f; 
    constexpr float DEF_AMPL_MM=2.0f;

    constexpr float DEF_CNTR_MM=7.5f;
    constexpr float DEF_LLIM_MM=2.0f;
    constexpr float DEF_ULIM_MM=2.0f;
};
enum direction_t{DIR_FORWARD, DIR_BACKWARD};
struct stroke_t
{
    direction_t direction;
    uint32_t total_time_us;
    int32_t steps_corr_static;//tuned during many periods (I part of PI)
    int32_t abs_peak_enctck;

    int8_t errors_sign_num;//incr/decr for each period. if it reaches a threshold then incr/decr static correction
};

#define STP_CHNGEFLG_FREQ   0
#define STP_CHNGEFLG_AMPL   1
#define STP_CHNGEFLG_CENT   2
class movement_profile_t
{
    float frequency_hz;
    float amplitude_mm;//movent is between center +/- amp/2
    float center_mm;

    float lower_limit_mm;
    float upper_limit_mm;
    float screw_mm;

    SemaphoreHandle_t mutex;
    stroke_t cycle[2];
    uint8_t change_flags;
    bool stroke_idx;
    bool stop_cond;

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
    float get_abs_upper_limit_mm() const {return screw_mm-upper_limit_mm;}
    float get_screw() const {return screw_mm;}
    
    stroke_t* get_current_stroke() {return &(cycle[stroke_idx]);}
    stroke_t* get_stroke(bool _stroke_idx) {return &(cycle[_stroke_idx]);}

    bool get_stroke_idx() const {return stroke_idx;}
    bool get_stop_cond() const {return stop_cond;}
    uint8_t get_change_flags() const {return change_flags;}

    /*settery*/
    esp_err_t set_freq(float *val);
    esp_err_t set_ampl(float *val);
    esp_err_t set_llim(float *val);
    esp_err_t set_ulim(float *val);
    esp_err_t set_center(float *val);
    esp_err_t set_screw(float *val);

    void set_stop_cond(bool _cond){stop_cond=_cond;}
    void set_stroke_idx(uint8_t _idx) {stroke_idx=_idx;}

    void incr_stroke_idx(){stroke_idx=!stroke_idx;}
    void reset_stroke_idx() {stroke_idx=0;}
    void recalculate_cycle();
    
    private:
    void adjust_default_settings();
};
extern movement_profile_t *global_move_profile;

int32_t distance_to_uSteps(float distance_mm);
uint16_t frequency_to_step_time_us(float frequency_hz, uint32_t steps_per_period);

/*==============================================================================================*/
/* STEPPER CONTROL                                                                              */
/*==============================================================================================*/

void task_stp_main(void *args);
void stepper_init();

namespace STP
{
    constexpr uint8_t QSIZE=8;
    enum stepper_state_t {
        IDLE, 
        OSCILATING, 
        OSC_START,
        POSITIONING,
        PARKING,
        PARKED,
        FAULT,
        CALIBRATION,
    };
    namespace NTCODE
    {
        constexpr uint8_t NOP           =0x00;
        constexpr uint8_t START_OSC     =0x01;
        constexpr uint8_t STOP_OSC      =0x02;
        constexpr uint8_t ESTOP         =0x03;
        constexpr uint8_t EESTOP        =0x04;
        constexpr uint8_t PICK_UP       =0x05;
        constexpr uint8_t PARK          =0x06;
        constexpr uint8_t ENABLE        =0x07;
        constexpr uint8_t DISABLE       =0x08;
        constexpr uint8_t DEBUG         =0x09;
        constexpr uint8_t MOVE_FINISHED =0x0A;
        constexpr uint8_t START_PROCED  =0x0B;
        constexpr uint8_t STOP_PROCED   =0x0C;
        constexpr uint8_t RESET         =0x0D;
        constexpr uint8_t STALL_DETECT  =0x0E;
    };
    namespace MOVE
    {
        //osc static correct
        constexpr uint8_t CORRSTA_MAX_STEPS     =50;
        constexpr uint8_t CORRSTA_THR_STEPS     =5;
        constexpr uint8_t CORRSTA_THR_PERIODS   =5;
        constexpr uint8_t CORRSTA_CRMNT_STEPS   =5;

        constexpr uint8_t CORR_MAX_RETRY            =3;
        constexpr float CORR_POS_TOLERANACE_MM      =0.05f;
        constexpr float SPEED_MMPSEC                =5.0f;
        constexpr uint8_t RETVAL_CONTINUE           =3;
        constexpr uint16_t MAX_STROKE_STEPS     =3200; //arbitrary - at 16 ustep_mult this is a full rotation (47.123 mm of translation)

        constexpr float CAL_MAX_DIST_MM         =28.0f; //more than actual stage length
        constexpr float CAL_SPEED_MMPSEC        =10.0f;
        constexpr uint8_t CAL_BLANKING_MS       =60;
    };
};

extern rmt_channel_handle_t rmt_tx;
extern rmt_tx_channel_config_t rmt_cfg;
extern rmt_encoder_handle_t copy_encoder;
extern rmt_copy_encoder_config_t copy_encoder_config;

extern rmt_symbol_word_t single_step;
class stepper_t
{
    SemaphoreHandle_t mutex;
    STP::stepper_state_t state;
    STP::stepper_state_t after_reset_state;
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
    bool skip_stroke_eval;

    rmt_symbol_word_t stroke_buffer[STP::MOVE::MAX_STROKE_STEPS]; //holds the acceleration ramp
    rmt_symbol_word_t stroke_steady;
public:
    stepper_t(movement_profile_t *_move_profile, i2c_dev_t* _enc);
    
    //high level commands
    void estop();
    void eestop();
    void start_oscillations();
    void stop_oscillations();
    void pick_up();
    void park();
    void enable();
    void disable();
    void start_procedure();
    void stop_procedure();
    void reset();
    void set_state(STP::stepper_state_t new_state);

    //getters
    bool                    get_enabled() const {return enabled;}
    SemaphoreHandle_t       get_mutex() const {return mutex;}
    STP::stepper_state_t    get_state() const {return state;}
    float                   get_current_pos_mm() const {return (float)absolute_enctck*STATIC_PARAM::MM_PER_ENCTCK;}
    int32_t                 get_absolute_enctck() const {return absolute_enctck;}
    uint16_t                get_last_raw_enctck() const {return last_raw_enctck;}

    //internal callbacks
    void continue_osc();
    void move_finished_handler();
    void stall_detected_handler();

    #if DEBUG_TMC_SG_MONITOR
    esp_err_t debug_poll_calib(uint16_t *sg_result, uint32_t *tstep);
    #endif

private:
    esp_err_t move(float distance, direction_t direction, uint32_t total_time_us, uint16_t* last_step_time=nullptr);
    esp_err_t move_to(float destination_mm, float speed_mmpsec=STP::MOVE::SPEED_MMPSEC);
    esp_err_t move_constant(float distance, direction_t direction, float speed_mmpsec);
    void set_enabled(bool enabled);
    void set_direction(direction_t direction);
    uint8_t correct_move_to();

    void set_stall_intr_enabled(bool _enabled);

    void reset_absolute_pos_accumulator();
    esp_err_t update_absolute_position_enctck();
    esp_err_t execute_move(uint32_t steps, direction_t direction, uint32_t total_time_us, uint16_t* last_step_time=nullptr);
};
extern stepper_t *stepper;

/*==============================================================================================*/
/* REMOTE INTERFACE                                                                             */
/*==============================================================================================*/

void task_com_main(void *args);
extern QueueHandle_t task_com_queue;
extern QueueHandle_t com_tx_queue;
extern QueueSetHandle_t com_queueset;
void com_init();

namespace COM
{
    constexpr uint8_t QSIZE=4;
    constexpr uint8_t TX_QSIZE=4;

    struct unprompted_frame_pack
    {
        COM_PROTOCOL::OPCODE opcode;
        COM_PROTOCOL::REGISTER reg;
        uint32_t data;
    };

    namespace UART
    {
        constexpr gpio_num_t RX_PIN=GPIO_NUM_42;
        constexpr gpio_num_t TX_PIN=GPIO_NUM_41;
        constexpr uart_port_t PORT=UART_NUM_1;
        constexpr uint16_t RX_BUF_SIZE=256;
        constexpr uint16_t TX_BUF_SIZE=256;
        constexpr uint8_t UART_EVNT_QUEUE_LEN=16;
    }

    union __attribute__((packed)) Frame
    {
        uint8_t raw[COM_PROTOCOL::FRAME_SIZE];
        struct __attribute__((packed))
        {
            uint8_t start[2];
            uint8_t transact_id;
            COM_PROTOCOL::OPCODE opcode;
            COM_PROTOCOL::REGISTER reg;
            uint32_t data;
            uint16_t crc;
        };
    };

    namespace NTCODE
    {
        constexpr uint8_t NOP=0x00;
    };
}
void schedule_state_message(STP::stepper_state_t state);
uint32_t state_to_code(STP::stepper_state_t state);

class Communicator_t
{
    SemaphoreHandle_t mutex;
    uint8_t loading_frame_idx;//for keeping track of split frames
    COM::Frame loading_frame;
    movement_profile_t *move_profile;
    uint8_t next_unprompted_tid;

    public: 
        Communicator_t(movement_profile_t * _move_profile);
        void parse_rx_bytes(const uint8_t* data, uint8_t len);
        void reset_parser();
        void send_frame(uint8_t transact_id, COM_PROTOCOL::OPCODE opcode, COM_PROTOCOL::REGISTER reg, uint32_t data);
        void send_frame_unpromted(COM::unprompted_frame_pack frame_pack);

    private:
        void process_loaded_frame();
        uint16_t calc_CRC16(COM::Frame *frame);
        esp_err_t validate_CRC16(COM::Frame *frame);

        esp_err_t read_register(COM_PROTOCOL::REGISTER reg, uint32_t *data);
        esp_err_t write_register(COM_PROTOCOL::REGISTER reg, uint32_t *data);
        uint8_t get_command_ntcode(uint32_t command_code);
};
extern Communicator_t* Comm;

static inline uint32_t float_to_u32(float val)
{
    uint32_t out=0;
    memcpy(&out, &val, sizeof(uint32_t));
    return out;
}
static inline float u32_to_float(uint32_t val)
{
    float out=0;
    memcpy(&out, &val, sizeof(float));
    return out;
}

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

