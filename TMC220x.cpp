#include "header.h"


tmc22_t *tmc_stepper;
void tmc_init()
{
    tmc_stepper=new tmc22_t(TMC_ADDR, TMC_PORT, TMC_RX_GPIO, TMC_TX_GPIO);
    if(tmc_stepper==nullptr) CRIT_ERROR("TMC", "instance creation error");
}


tmc22_t::tmc22_t(uint8_t _addr, uart_port_t _port, gpio_num_t _rx_pin, gpio_num_t _tx_pin)
:addr(_addr), port(_port)
{
    mutex=xSemaphoreCreateMutex();
    if(mutex==NULL) CRIT_ERROR("TMC", "mutex creation error");

    //uart
    uart_config_t uart_config
    {
        .baud_rate=TMC_BAUD,
        .data_bits=UART_DATA_8_BITS,
        .parity   =UART_PARITY_DISABLE,
        .stop_bits=UART_STOP_BITS_1,
        .flow_ctrl=UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh=0,
        .source_clk=UART_SCLK_DEFAULT,
        .flags=
        {
            .allow_pd=0,
            .backup_before_sleep=0
        },
    };
    
    ESP_ERROR_CHECK(uart_param_config(_port, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(_port, _tx_pin, _rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    ESP_ERROR_CHECK(uart_driver_install(_port, TMC_UART_RX_BUFSIZ, TMC_UART_TX_BUFSIZ, 0, nullptr, 0));
}

esp_err_t tmc22_t::write_register(uint8_t reg, uint32_t data)
{
    uint8_t frame[TMC_UART_WRITE_FRAME_SIZ];

    frame[0]=0x05;              //sync nibble + reserved
    frame[1]=addr&0x03;         //device address
    frame[2]=(reg&0x7F)|0x80;   //register address + write bit
    
    //data
    frame[3]=(data>>24);
    frame[4]=(data>>16);
    frame[5]=(data>>8);
    frame[6]=(data>>0);

    frame[7]=calculate_CRC(frame, TMC_UART_WRITE_FRAME_SIZ-1);

    esp_err_t err=send_traffic(frame, TMC_UART_WRITE_FRAME_SIZ);
    if(err!=ESP_OK) return err;

    /*ignoring the echo*/
    err=uart_flush_input(port);

    return err;
}

esp_err_t tmc22_t::read_register(uint8_t reg, uint32_t *data)
{
    *data=0x00;
    uint8_t frame[TMC_UART_READ_FRAME_SIZ];

    frame[0]=0x05;              //sync nibble + reserved
    frame[1]=addr&0x03;         //device address
    frame[2]=(reg&0x7F)|0x00;   //register address + read bit

    frame[3]=calculate_CRC(frame, TMC_UART_READ_FRAME_SIZ-1);

    esp_err_t err=send_traffic(frame, TMC_UART_READ_FRAME_SIZ);
    if(err!=ESP_OK) 
    {
        ESP_LOGI("TMC", "send traffic: %s", esp_err_to_name(err));
        return err; 
    }

    uint8_t traffic[TMC_UART_REPLY_FRAME_SIZ+TMC_UART_READ_FRAME_SIZ];
    
    /*read reply*/
    uint8_t len=uart_read_bytes(port, traffic, sizeof(traffic), pdMS_TO_TICKS(50));
    ESP_LOGI("TMC", "traffic len: %d", len);
    ESP_LOGI("TMC", "traffic: %02X %02X %02X %02X | %02X %02X %02X %02X %02X %02X %02X %02X",
        traffic[0], traffic[1], traffic[2], traffic[3], traffic[4],  traffic[5], 
        traffic[6], traffic[7], traffic[8], traffic[9], traffic[10], traffic[11]);

    const uint8_t*reply;
    if(len==TMC_UART_REPLY_FRAME_SIZ) reply=&traffic[0];//only reply
    else
    {
        if(len==sizeof(traffic)) reply=&traffic[4]; //reply+echo
        else return ESP_ERR_TIMEOUT;
    }

    //ESP_LOGI("TMC", "echo: %02X%02X %02X %02X", traffic[0], traffic[1], traffic[2], traffic[3]);
    ESP_LOGI("TMC", "reply: 0x%02X%02X %02X %02X%02X%02X%02X %02X", reply[0], reply[1], reply[2], reply[3], reply[4], reply[5], reply[6], reply[7]);
    if(calculate_CRC(reply, TMC_UART_REPLY_FRAME_SIZ-1)!=reply[7]) return ESP_ERR_INVALID_CRC;


    /*parse into data*/
    *data=
        ((uint32_t)reply[3])<<24|
        ((uint32_t)reply[4])<<16|
        ((uint32_t)reply[5])<<8|
        ((uint32_t)reply[6]);


    return ESP_OK;
}

esp_err_t tmc22_t::send_traffic(const uint8_t *frame, uint8_t len)
{
    esp_err_t err;
    
    err=uart_flush_input(port);
    if(err!=ESP_OK) return err;

    ESP_LOGI("TMC", "sent traffic (read): %02X %02X %02X %02X",
        frame[0], frame[1], frame[2], frame[3]);

    if(uart_write_bytes(port, frame, len)!=len)
        return ESP_FAIL; 
    
    err=uart_wait_tx_done(port, pdMS_TO_TICKS(50));
    return err;
}

/*calculates the CRC for the len number of data bytes*/
uint8_t tmc22_t::calculate_CRC(const uint8_t *frame, uint8_t len)
{
    uint8_t crc=0;
    for(uint8_t i=0; i<len; i++)
    {
        uint8_t curr_byte=frame[i];
        for(uint8_t bit=0; bit<8; bit++)
        {
            if(((crc>>7)^(curr_byte&0x01))!=0) crc=((crc<<1)^0x07);
            else crc=(crc<<1);

            curr_byte>>=1;
        }
    }
    return crc;
}

//  uart_config_t uart_config
//     {
//         .baud_rate=COM_UART_BAUDRATE,
//         .data_bits=UART_DATA_8_BITS,
//         .parity   =UART_PARITY_DISABLE,
//         .stop_bits=UART_STOP_BITS_1,
//         .flow_ctrl=UART_HW_FLOWCTRL_DISABLE,
//         .rx_flow_ctrl_thresh=0,
//         .source_clk=UART_SCLK_DEFAULT,
//         .flags=
//         {
//             .allow_pd=0,
//             .backup_before_sleep=0
//         }
//     };
// ESP_ERROR_CHECK(uart_driver_install(COM_UART_PORT, UART_RX_BUFFSIZ, UART_TX_BUFFSIZ, UART_QUEUE_DEPTH, &uart_queue, 0));
//     ESP_ERROR_CHECK(uart_param_config(COM_UART_PORT, &uart_config));