#include "header.h"

tmc22_t::tmc22_t(uint8_t _addr, uart_port_t _port, gpio_num_t _rx_pin, gpio_num_t _tx_pin)
:addr(_addr), port(_port)
{
    //uart
    uart_config_t uart_config
    {
        .baud_rate=TMC::UART::BAUD,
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
    ESP_ERROR_CHECK(uart_driver_install(_port, TMC::UART::RX_BUFSIZ, TMC::UART::TX_BUFSIZ, 0, nullptr, 0));
}

esp_err_t tmc22_t::write_register(uint8_t reg, uint32_t data)
{
    esp_err_t err=ESP_OK;
    #if TMC_CONFIRM_WRITE
        uint32_t data_pre=0xFU;
        err=read_register(TMC::REG::IFCNT, &data_pre);
        if(err!=ESP_OK) return err;
        data_pre=(data_pre+1U)&0xFFU;
    #endif


    uint8_t frame[TMC::UART::WRITE_FRAME_SIZ];

    frame[0]=0x05;              //sync nibble + reserved
    frame[1]=addr&0x03;         //device address
    frame[2]=(reg&0x7F)|0x80;   //register address + write bit
    
    //data
    frame[3]=(data>>24);
    frame[4]=(data>>16);
    frame[5]=(data>>8);
    frame[6]=(data>>0);

    frame[7]=calculate_CRC(frame, TMC::UART::WRITE_FRAME_SIZ-1);

    err=send_traffic(frame, TMC::UART::WRITE_FRAME_SIZ);
    if(err!=ESP_OK) return err;

    /*ignoring the echo*/
    uint8_t len=uart_read_bytes(port, frame, sizeof(frame), pdMS_TO_TICKS(50));
    if(len!=sizeof(frame)) return ESP_ERR_TIMEOUT;

    #if TMC_CONFIRM_WRITE
        uint32_t data_post=0xFU;
        err=read_register(TMC::REG::IFCNT, &data_post);
        if(err!=ESP_OK) return err;
        data_post=data_post&0xFFU;
        if(data_post!=data_pre) 
        {
            ESP_LOGW("TMC", "write fail (IFCNT discrep)");
            return ESP_FAIL;
        }
    #endif

    return err;
}

esp_err_t tmc22_t::read_register(uint8_t reg, uint32_t *data)
{
    *data=0xff;
    uint8_t frame[TMC::UART::READ_FRAME_SIZ];

    frame[0]=0x05;              //sync nibble + reserved
    frame[1]=addr&0x03;         //device address
    frame[2]=(reg&0x7F)|0x00;   //register address + read bit

    frame[3]=calculate_CRC(frame, TMC::UART::READ_FRAME_SIZ-1);

    esp_err_t err=send_traffic(frame, TMC::UART::READ_FRAME_SIZ);
    if(err!=ESP_OK) return err; 

    uint8_t traffic[TMC::UART::REPLY_FRAME_SIZ+TMC::UART::READ_FRAME_SIZ];
    
    /*read reply*/
    uint8_t len=uart_read_bytes(port, traffic, sizeof(traffic), pdMS_TO_TICKS(50));

    const uint8_t*reply;
    if(len==TMC::UART::REPLY_FRAME_SIZ) reply=&traffic[0];//only reply
    else
    {
        if(len==sizeof(traffic)) reply=&traffic[4]; //reply+echo
        else return ESP_ERR_TIMEOUT;
    }

    if(calculate_CRC(reply, TMC::UART::REPLY_FRAME_SIZ-1)!=reply[7]) return ESP_ERR_INVALID_CRC;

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

esp_err_t tmc22_t::configure()
{
    uint32_t value;
    esp_err_t err=ESP_OK;
    /*general config*/
    value=
        (1UL<<6)| //pdn_disable
        (1UL<<7); //mstep_REG::select
    err=write_register(TMC::REG::GCONF, value);
    if(err!=ESP_OK) return err;

    err=write_register(TMC::REG::TPWMTHRS, 0U);
    if(err!=ESP_OK) return err;

    /*CHOPCONF*/
    value=TMC::SETTINGS::CHOPCONF_DEF;
    value&=~(0x0fU<<24);
    value|=(calc_ustep_config(STATIC_PARAM::USTEP_MULT)<<24);
    value|=(TMC::SETTINGS::MRES_INTERP256<<28);
    err=write_register(TMC::REG::CHOPCONF, value);
    if(err!=ESP_OK) return err;

    return set_normal_param();
}

esp_err_t tmc22_t::set_current(uint32_t ihold, uint32_t irun, uint32_t iholddelay)
{
    return write_register(TMC::REG::CURRENT, (ihold<<0)|(irun<<8)|(iholddelay<<16));
}

esp_err_t tmc22_t::set_normal_param()
{
    esp_err_t err=set_current(
        TMC::SETTINGS::NORMAL::CURRENT_HOLD,
        TMC::SETTINGS::NORMAL::CURRENT_RUN,
        TMC::SETTINGS::HOLDDELAY);
    if(err!=ESP_OK) return err;

    err=write_register(TMC::REG::TCOOLTHRS, TMC::SETTINGS::NORMAL::TCOOLTHRS);
    if(err!=ESP_OK) return err;

    return write_register(TMC::REG::SGTHRS, TMC::SETTINGS::NORMAL::SGTHRS);
}

esp_err_t tmc22_t::set_calibration_param()
{
    esp_err_t err=set_current(
        TMC::SETTINGS::CALIB::CURRENT_HOLD,
        TMC::SETTINGS::CALIB::CURRENT_RUN,
        TMC::SETTINGS::HOLDDELAY);
    if(err!=ESP_OK) return err;

    err=write_register(TMC::REG::TCOOLTHRS, TMC::SETTINGS::CALIB::TCOOLTHRS);
    if(err!=ESP_OK) return err;

    return write_register(TMC::REG::SGTHRS, TMC::SETTINGS::CALIB::SGTHRS);
}

esp_err_t tmc22_t::benchtest_read_sg_result(uint16_t *sg_result)
{
    uint32_t raw=0;
    esp_err_t err=read_register(TMC::REG::SG_RESULT, &raw);
    if(err!=ESP_OK) return err;
    *sg_result=(uint16_t)(raw&0x3FFU);
    return ESP_OK;
}

esp_err_t tmc22_t::benchtest_read_tstep(uint32_t *tstep)
{
    uint32_t raw=0;
    esp_err_t err=read_register(TMC::REG::TSTEP, &raw);
    if(err!=ESP_OK) return err;
    *tstep=raw&0xFFFFFU;
    return ESP_OK;
}


uint32_t tmc22_t::calc_ustep_config(uint16_t ustep)
{
    uint32_t mask;
    switch(ustep)
    {
        case 1:     mask=0x8U; break;
        case 2:     mask=0x7U; break;
        case 4:     mask=0x6U; break;
        case 8:     mask=0x5U; break;
        case 16:    mask=0x4U; break;
        case 32:    mask=0x3U; break;
        case 64:    mask=0x2U; break;
        case 128:   mask=0x1U; break;
        case 256:   mask=0x0U; break;
        default:    mask=0x8U; break;//treated as fullstep
    }
    return mask;
}