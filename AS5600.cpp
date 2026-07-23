#include "header.h"

i2c_dev_t *enc_dev;

esp_err_t encoder_init()
{
    enc_dev=new i2c_dev_t;
    
    esp_err_t err=as56_init_dev(
        enc_dev,
        ENC_ADDR,
        ENC_I2C_PORT,
        I2C0_SDA,
        I2C0_SCL
    );
    #if DEBUG_AS56_MISSING_FAIL
        ESP_ERROR_CHECK(err);//exit on fail
    #else
        if(err!=ESP_OK) 
        {
            ESP_LOGE("ENC", "No device detected, check and reset");
            vTaskDelay(portMAX_DELAY);
            return err;
        }
    #endif
    ESP_ERROR_CHECK(as56_set_SF(enc_dev, as56_SF_t::SF4));

    uint8_t status;
    ESP_ERROR_CHECK(as56_get_status(enc_dev, &status));
    if(((status>>5)&0x01)==0) 
    {
        ESP_LOGW("ENC", "magnet not detected: %x", status);
        return ESP_ERR_INVALID_STATE;
    }

    if(((status>>4)&0x01)==1) 
    {
        ESP_LOGW("ENC", "field too weak: %x", status);
        return ESP_ERR_INVALID_STATE;
    }

    if(((status>>3)&0x01)==1) 
    {
        ESP_LOGW("ENC", "field too strong: %x", status);
        return ESP_ERR_INVALID_STATE;
    }

    ESP_LOGI("ENC", "AS5600 encoder initialized. Status: %x (OK)", status);
    return ESP_OK;
}

esp_err_t as56_init_dev(i2c_dev_t *dev, uint8_t addr, i2c_port_t port, gpio_num_t SDA_pin, gpio_num_t SCL_pin)
{
    if(dev==nullptr) return ESP_ERR_INVALID_ARG;
    esp_err_t err;

    memset(dev, 0, sizeof(i2c_dev_t));
    dev->addr=addr;
    dev->port=port;
    dev->cfg.scl_io_num=SCL_pin;
    dev->cfg.sda_io_num=SDA_pin;
    dev->cfg.master.clk_speed=100000;//100kHz

    err=i2c_dev_create_mutex(dev);
    if(err!=ESP_OK) return err;

    //check presence
    err=i2c_dev_check_present(dev);
    if(err!=ESP_OK) return err;
    return err;
}

esp_err_t as56_set_SF(i2c_dev_t *dev, as56_SF_t SF_settings)
{
    if(dev==nullptr) return ESP_ERR_INVALID_ARG;

    uint8_t cfg_bytes[2]={SF_settings, 0x0C};
    return i2c_dev_write_reg(dev, AS5600_REG_CONFIG, cfg_bytes, sizeof(cfg_bytes));
}

esp_err_t as56_get_raw_angle(i2c_dev_t *dev, uint16_t* raw_angle_ticks)
{
    uint8_t data[2]={0};
    esp_err_t err=i2c_dev_read_reg(dev, AS5600_REG_RAW_ANGLE, data, sizeof(data));
    if(err==ESP_OK) *raw_angle_ticks=((uint16_t)data[0]<<8)|data[1];
    else            *raw_angle_ticks=0xffff;            
    return err;
}

esp_err_t as56_get_status(i2c_dev_t *dev, uint8_t* status)
{
    uint8_t data;
    esp_err_t err=i2c_dev_read_reg(dev, AS5600_REG_STATUS, &data, sizeof(data));
    if(err==ESP_OK) *status=data;
    else            *status=0xff;
    return err;
}