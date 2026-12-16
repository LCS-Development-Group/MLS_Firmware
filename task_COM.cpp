#include "header.h"

QueueSetHandle_t com_queueset;
QueueHandle_t uart_evnt_queue;
QueueHandle_t com_tx_queue;
uint8_t temp_buff_len=64;
Communicator_t* Comm=nullptr;

void task_com_main(void *args)
{
    uint8_t ntcode=COM::NTCODE::NOP;
    uart_event_t event={};
    uint8_t temp_buff[temp_buff_len];
    QueueSetMemberHandle_t activated_queue;
    COM::unprompted_frame_pack tx_frame;
    while(true)
    {
        activated_queue=xQueueSelectFromSet(com_queueset, portMAX_DELAY);
        if(activated_queue==uart_evnt_queue)
        {
            if(xQueueReceive(uart_evnt_queue, &event, 0)==pdPASS)//replace wait with zero when part of a set
            {
                if(event.type==UART_DATA)
                {
                    uint8_t to_read=(event.size<temp_buff_len) ? event.size: temp_buff_len;
                    int16_t read_len=uart_read_bytes(COM::UART::PORT, temp_buff, to_read, 0);
                    if(read_len<=0) continue;
                    Comm->parse_rx_bytes(temp_buff, read_len);
                }
                else if(event.type==UART_FIFO_OVF || event.type==UART_BUFFER_FULL)
                {
                    uart_flush_input(COM::UART::PORT);
                    xQueueReset(uart_evnt_queue);
                    Comm->reset_parser();
                }
            }
        }
        else if(activated_queue==com_tx_queue)
        {
            if(xQueueReceive(com_tx_queue, &tx_frame, 0)==pdTRUE)
            {
                Comm->send_frame_unpromted(tx_frame);
            }
        }
        else if(activated_queue==task_COM_queue)
        {
            if(xQueueReceive(task_COM_queue, &ntcode, 0)==pdTRUE)
            {
                
            }
        }
    }
}

void com_init()
{
    uart_config_t cfg={};
    cfg.baud_rate=115200;
    cfg.data_bits=UART_DATA_8_BITS;
    cfg.parity=UART_PARITY_DISABLE;
    cfg.stop_bits=UART_STOP_BITS_1;
    cfg.flow_ctrl=UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk=UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_param_config(COM::UART::PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(COM::UART::PORT, COM::UART::TX_PIN, COM::UART::RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    ESP_ERROR_CHECK(uart_driver_install(
        COM::UART::PORT,
        COM::UART::RX_BUF_SIZE,
        COM::UART::TX_BUF_SIZE,
        COM::UART::UART_EVNT_QUEUE_LEN,
        &uart_evnt_queue,
        0));

    uart_set_rx_full_threshold(COM::UART::PORT, 32);
    uart_set_rx_timeout(COM::UART::PORT, 2);

    com_tx_queue=xQueueCreate(COM::TX_QSIZE, sizeof(COM::unprompted_frame_pack));
    configASSERT(com_tx_queue!=NULL);

    com_queueset=xQueueCreateSet(COM::UART::UART_EVNT_QUEUE_LEN+COM::QSIZE+COM::TX_QSIZE);
    xQueueAddToSet(task_COM_queue, com_queueset);
    xQueueAddToSet(uart_evnt_queue, com_queueset);
    xQueueAddToSet(com_tx_queue, com_queueset);

    Comm=new Communicator_t(global_move_profile);
    configASSERT(Comm!=nullptr);
}

Communicator_t::Communicator_t(movement_profile_t * _move_profile):move_profile(_move_profile)
{
    loading_frame_idx=0;
    next_unprompted_tid=COM_PROTOCOL::PROMPTED_TID_RANGE+1;
}

void Communicator_t::parse_rx_bytes(const uint8_t* data, uint8_t len)
{
    for(uint8_t i=0; i<len; i++)
        {
            if(loading_frame_idx==0 && data[i]!=COM_PROTOCOL::START_BYTES[0])
            {
                continue;
            }
            if(loading_frame_idx==1 && data[i]!=COM_PROTOCOL::START_BYTES[1])
            {
                loading_frame_idx=(data[i]==COM_PROTOCOL::START_BYTES[0]) ? 1 : 0;
                continue;
            }

            loading_frame.raw[loading_frame_idx++]=data[i];
            if(loading_frame_idx==COM_PROTOCOL::FRAME_SIZE)
            {
                process_loaded_frame();
                loading_frame_idx=0;
            }
        }
}

void Communicator_t::process_loaded_frame()
{
    if(validate_CRC16(&loading_frame)!=ESP_OK)
    {
        send_frame(loading_frame.transact_id, COM_PROTOCOL::OPCODE::WRITE_NACK, loading_frame.reg, (uint32_t)COM_PROTOCOL::SPECIAL_DATA::NOP);
        return;
    }

    uint8_t tid=loading_frame.transact_id;
    COM_PROTOCOL::REGISTER reg=loading_frame.reg;
    uint32_t data=loading_frame.data;
    esp_err_t result;
    switch(loading_frame.opcode)
    {
    case COM_PROTOCOL::OPCODE::READ_REQ:
        result=read_register(loading_frame.reg, &data);
        if(result==ESP_OK) send_frame(tid, COM_PROTOCOL::OPCODE::READ_ACK, loading_frame.reg, data);
        else send_frame(tid, COM_PROTOCOL::OPCODE::READ_NACK, loading_frame.reg, data);
        break;

    case COM_PROTOCOL::OPCODE::WRITE_REQ:
        result=write_register(loading_frame.reg, &data);
        if(result==ESP_OK) send_frame(tid, COM_PROTOCOL::OPCODE::WRITE_ACK, reg, data);
        else send_frame(tid, COM_PROTOCOL::OPCODE::WRITE_NACK, reg, data);
        break;
    
    default:
        send_frame(tid, COM_PROTOCOL::OPCODE::WRITE_NACK, reg, (uint32_t)COM_PROTOCOL::SPECIAL_DATA::NOP);
        break;
    }

}

uint16_t Communicator_t::calc_CRC16(COM::Frame *frame)
{
    uint16_t crc=0xFFFF;
    const uint8_t* payload=&frame->raw[2];

    for(uint8_t i=0; i<COM_PROTOCOL::PAYLOAD_SIZE; i++)
    {
        crc^=(uint16_t)payload[i]<<8;
        for(uint8_t bit=0; bit<8; bit++)
        {
            if(crc&0x8000) crc=(crc<<1)^0x1021;
            else crc<<=1;
        }
    }
    return crc;
}
esp_err_t Communicator_t::validate_CRC16(COM::Frame *frame)
{
    uint16_t calculated_CRC=this->calc_CRC16(frame);
    if(calculated_CRC!=frame->crc) return ESP_ERR_INVALID_CRC;
    else return ESP_OK;
}

void Communicator_t::reset_parser()
{
    loading_frame_idx=0;
}

void Communicator_t::send_frame(uint8_t transact_id, COM_PROTOCOL::OPCODE opcode, COM_PROTOCOL::REGISTER reg, uint32_t data)
{
    COM::Frame tx_frame={};
    tx_frame.start[0]=COM_PROTOCOL::START_BYTES[0];
    tx_frame.start[1]=COM_PROTOCOL::START_BYTES[1];
    tx_frame.transact_id=transact_id;
    tx_frame.opcode=opcode;
    tx_frame.reg=reg;
    tx_frame.data=data;
    tx_frame.crc=calc_CRC16(&tx_frame);

    uart_write_bytes(COM::UART::PORT, tx_frame.raw, COM_PROTOCOL::FRAME_SIZE);
}

esp_err_t Communicator_t::read_register(COM_PROTOCOL::REGISTER reg, uint32_t *data)
{
    using namespace COM_PROTOCOL;
    *data=(uint32_t)SPECIAL_DATA::NOP;
    esp_err_t result=ESP_OK;

    switch(reg)
    {
    case REGISTER::AMPL:
        xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
        *data=float_to_u32(move_profile->get_amplitude_mm());
        xSemaphoreGive(move_profile->get_mutex());
        break;

    case REGISTER::FREQ:
        xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
        *data=float_to_u32(move_profile->get_frequency_hz());
        xSemaphoreGive(move_profile->get_mutex());
        break;

    case REGISTER::CENTER:
        xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
        *data=float_to_u32(move_profile->get_center_mm());
        xSemaphoreGive(move_profile->get_mutex());
        break;

    case REGISTER::STATUS:
        xSemaphoreTake(stepper->get_mutex(), portMAX_DELAY);
        *data=state_to_code(stepper->get_state());
        xSemaphoreGive(stepper->get_mutex());
        break;

    case REGISTER::LLIM:
        xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
        *data=float_to_u32(move_profile->get_lower_limit_mm());
        xSemaphoreGive(move_profile->get_mutex());
        break;

    case REGISTER::ULIM:
        xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
        *data=float_to_u32(move_profile->get_upper_limit_mm());
        xSemaphoreGive(move_profile->get_mutex());
        break;
    
    case REGISTER::SCREW:
        xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
        *data=float_to_u32(move_profile->get_screw());
        xSemaphoreGive(move_profile->get_mutex());
        break;

    default:
        return ESP_FAIL;
    }
    return result;
}

esp_err_t Communicator_t::write_register(COM_PROTOCOL::REGISTER reg, uint32_t *data)
{
    using namespace COM_PROTOCOL;
    esp_err_t result;
    float float_data=u32_to_float(*data);

    switch(reg)
    {
    case REGISTER::COMMAND:
        {
            uint8_t ntcode=this->get_command_ntcode(*data);
            if(ntcode==STP::NTCODE::NOP) result=ESP_FAIL;
            else
            {   
                if(ntcode==STP::NTCODE::ESTOP or ntcode==STP::NTCODE::EESTOP) xQueueSendToFront(task_STP_queue, &ntcode, portMAX_DELAY);
                else xQueueSend(task_STP_queue, &ntcode, portMAX_DELAY);
                result=ESP_OK;
            }
        }
        return result;

    case REGISTER::SERVO_0_ANG://TBD
        result=ESP_OK;
        break;

    case REGISTER::AMPL:
        xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
        result=move_profile->set_ampl(&float_data);
        xSemaphoreGive(move_profile->get_mutex());
        break;

    case REGISTER::CENTER:
        xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
        result=move_profile->set_center(&float_data);
        xSemaphoreGive(move_profile->get_mutex());
        break;

    case REGISTER::FREQ:
        xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
        result=move_profile->set_freq(&float_data);
        xSemaphoreGive(move_profile->get_mutex());
        break;

    case REGISTER::LLIM:
        xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
        result=move_profile->set_llim(&float_data);
        xSemaphoreGive(move_profile->get_mutex());
        break;

    case REGISTER::ULIM:
        xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
        result=move_profile->set_ulim(&float_data);
        xSemaphoreGive(move_profile->get_mutex());
        break;
    
    default:
        result=ESP_FAIL;
        break;
    }
    *data=float_to_u32(float_data);
    return result;
}

uint8_t Communicator_t::get_command_ntcode(uint32_t command_code)
{
    using namespace COM_PROTOCOL;
    COMMAND ns_code=(COMMAND)command_code;
    switch(ns_code)
    {
    case COMMAND::EESTOP:           return STP::NTCODE::EESTOP;
    case COMMAND::ESTOP:            return STP::NTCODE::ESTOP;
    case COMMAND::PARK:             return STP::NTCODE::PARK;
    case COMMAND::PICK_UP:          return STP::NTCODE::PICK_UP;
    case COMMAND::START_OSC:        return STP::NTCODE::START_OSC;
    case COMMAND::STOP_OSC:         return STP::NTCODE::STOP_OSC;
    case COMMAND::START_PROCEDURE:  return STP::NTCODE::START_PROCED;
    case COMMAND::STOP_PROCEDURE:   return STP::NTCODE::STOP_PROCED;
    case COMMAND::RESET:            return STP::NTCODE::RESET;
    
    default: return STP::NTCODE::NOP;
    }
}

void Communicator_t::send_frame_unpromted(COM::unprompted_frame_pack frame_pack)
{
    uint8_t tid=next_unprompted_tid;
    next_unprompted_tid++;
    if(next_unprompted_tid<=COM_PROTOCOL::PROMPTED_TID_RANGE) next_unprompted_tid=COM_PROTOCOL::PROMPTED_TID_RANGE+1;
    this->send_frame(tid, frame_pack.opcode, frame_pack.reg, frame_pack.data);
}

void schedule_state_message(STP::stepper_state_t state)
{
    COM::unprompted_frame_pack frame;
    frame.opcode=COM_PROTOCOL::OPCODE::UNPROMPTED;
    frame.data=state_to_code(state);
    frame.reg=COM_PROTOCOL::REGISTER::STATUS;
    xQueueSend(com_tx_queue, &frame, portMAX_DELAY);
}

uint32_t state_to_code(STP::stepper_state_t state)
{
    switch(state)
    {
        case STP::stepper_state_t::IDLE: return (uint32_t)COM_PROTOCOL::STATE_CODE::IDLE;
        case STP::stepper_state_t::OSCILATING: return (uint32_t)COM_PROTOCOL::STATE_CODE::OSCILATING;
        case STP::stepper_state_t::OSC_START: return (uint32_t)COM_PROTOCOL::STATE_CODE::OSC_START;
        case STP::stepper_state_t::POSITIONING: return (uint32_t)COM_PROTOCOL::STATE_CODE::POSITIONING;
        case STP::stepper_state_t::PARKING: return (uint32_t)COM_PROTOCOL::STATE_CODE::PARKING;
        case STP::stepper_state_t::PARKED: return (uint32_t)COM_PROTOCOL::STATE_CODE::PARKED;
        case STP::stepper_state_t::FAULT: return (uint32_t)COM_PROTOCOL::STATE_CODE::FAULT;
        case STP::stepper_state_t::CALIBRATION: return (uint32_t)COM_PROTOCOL::STATE_CODE::CALIBRATION;
    };
    return (uint32_t)COM_PROTOCOL::STATE_CODE::UNKNOWN;
}

int32_t distance_to_uSteps(float distance_mm)
{
    if(distance_mm<=0.0f) distance_mm*=(-1);
    return (uint32_t)(distance_mm*STATIC_PARAM::USTEPS_PER_MM+0.5f);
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