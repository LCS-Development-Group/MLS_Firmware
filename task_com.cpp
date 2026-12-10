#include "header.h"

TaskHandle_t task_com_handle;
QueueHandle_t task_com_queue;
QueueHandle_t uart_evnt_queue;
uint8_t temp_buff_len=64;
Communicator_t* Comm=nullptr;

void task_com_main(void *args)
{
    // uint8_t ntcode=0x00;
    uart_event_t event={};
    uint8_t temp_buff[temp_buff_len];
    while(true)
    {
        // if(xQueueReceive(task_com_queue, &ntcode, portMAX_DELAY)==pdTRUE)
        // {
        
        // }
        if(xQueueReceive(uart_evnt_queue, &event, portMAX_DELAY)==pdPASS)//replace wait with zero when part of a set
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

    Comm=new Communicator_t(global_move_profile);
    configASSERT(Comm!=nullptr);
}

Communicator_t::Communicator_t(movement_profile_t * _move_profile):move_profile(_move_profile)
{
    loading_frame_idx=0;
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
        *data=float_to_u32(movement_profile->get_ampl());
        xSemaphoreGive(move_profile->get_mutex());
        break;

    case REGISTER::FREQ:
        xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
        *data=float_to_u32(movement_profile->get_freq());
        xSemaphoreGive(move_profile->get_mutex());
        break;

    case REGISTER::CENTER:
        xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
        *data=float_to_u32(movement_profile->get_center());
        xSemaphoreGive(move_profile->get_mutex());
        break;

    case REGISTER::STATUS:
        xSemaphoreTake(stepper_controler->get_mutex(), portMAX_DELAY);
        *data=stepper_controler->get_state();
        xSemaphoreGive(stepper_controler->get_mutex());
        break;

    case REGISTER::LLIM:
        xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
        *data=float_to_u32(movement_profile->get_llim());
        xSemaphoreGive(move_profile->get_mutex());
        break;

    case REGISTER::ULIM:
        xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
        *data=float_to_u32(movement_profile->get_ulim());
        xSemaphoreGive(move_profile->get_mutex());
        break;
    
    case REGISTER::SCREW:
        xSemaphoreTake(move_profile->get_mutex(), portMAX_DELAY);
        *data=float_to_u32(movement_profile->get_screw());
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
        xSemaphoreTake(stepper_controler->get_mutex(), portMAX_DELAY);
        result=stepper_controler->command((COMMAND) *data);
        xSemaphoreGive(stepper_controler->get_mutex());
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