#include "MPU6050.h"
#include "usbd_cdc_if.h"  

static const float ACCEL_SCALE_LUT[4] = { 16384.0f , 8192.0f , 4096.0f , 2048.0 };
static const float GYRO_SCALE_LUT[4] = { 131.0f , 65.5f , 32.8f , 16.4f } ;

static float accel_lut_lookup(MPU6050_AccelScale scale)
{
    return ACCEL_SCALE_LUT[(scale >> 3) & 0x03];
}

static float gyro_lut_lookup(MPU6050_GyroScale scale)
{
    return GYRO_SCALE_LUT[(scale >> 3) & 0x03];
}
MPU6050_Status MPU6050_Init(MPU6050_t *dev, const MPU6050_Config *cfg)
{
    uint8_t who_am_i = 0;
    uint8_t reg_data;
 
    /* Copy config into the runtime instance */
    dev->hi2c            = cfg->hi2c;
    dev->dev_address      = cfg->dev_address;
    dev->i2c_timeout_ms   = (cfg->i2c_timeout_ms != 0U) ? cfg->i2c_timeout_ms : 100U;
    dev->accel_offset[0]  = dev->accel_offset[1] = dev->accel_offset[2] = 0.0f;
    dev->gyro_offset[0]   = dev->gyro_offset[1]  = dev->gyro_offset[2]  = 0.0f;
 
    HAL_Delay(50); /* Power-on settle time */

    HAL_I2C_Mem_Read(dev->hi2c, dev->dev_address, MPU6050_REG_WHO_AM_I, 1,
                      &who_am_i, 1, dev->i2c_timeout_ms);
 
    /* 1. Wake the device, use gyro X as clock source (more stable than internal osc) */
    reg_data = 0x01;
    HAL_I2C_Mem_Write(dev->hi2c, dev->dev_address, MPU6050_REG_PWR_MGMT_1, 1,
                       &reg_data, 1, dev->i2c_timeout_ms);
    HAL_Delay(50);
 
    /* 2. Digital low-pass filter */
    reg_data = (uint8_t)cfg->dlpf_filter;
    HAL_I2C_Mem_Write(dev->hi2c, dev->dev_address, MPU6050_REG_CONFIG, 1,
                       &reg_data, 1, dev->i2c_timeout_ms);
 
    /* 3. Sample rate divider */
    reg_data = cfg->sample_rate_div;
    HAL_I2C_Mem_Write(dev->hi2c, dev->dev_address, MPU6050_REG_SMPLRT_DIV, 1,
                       &reg_data, 1, dev->i2c_timeout_ms);
 
    /* 4. Accel / gyro full-scale range */
    MPU6050_SetAccelScale(dev, cfg->accel_scale);
    MPU6050_SetGyroScale(dev, cfg->gyro_scale);
 
    return (who_am_i == 0x68U || who_am_i == 0x98U) ? MPU6050_OK : MPU6050_ERR_NOT_FOUND;
}

MPU6050_Status MPU6050_SetAccelScale(MPU6050_t *dev, MPU6050_AccelScale scale)
{
    uint8_t reg_data = (uint8_t)scale;
    if (HAL_I2C_Mem_Write(dev->hi2c, dev->dev_address, MPU6050_REG_ACCEL_CONFIG, 1,
                           &reg_data, 1, dev->i2c_timeout_ms) != HAL_OK)
    {
        return MPU6050_ERR_I2C_WRITE;
    }
    dev->accel_scale_factor = accel_lut_lookup(scale);
    return MPU6050_OK;
}

MPU6050_Status MPU6050_SetGyroScale(MPU6050_t *dev, MPU6050_GyroScale scale)
{
    uint8_t reg_data = (uint8_t)scale;
    if (HAL_I2C_Mem_Write(dev->hi2c, dev->dev_address, MPU6050_REG_GYRO_CONFIG, 1,
                           &reg_data, 1, dev->i2c_timeout_ms) != HAL_OK)
    {
        return MPU6050_ERR_I2C_WRITE;
    }
    dev->gyro_scale_factor = gyro_lut_lookup(scale);
    return MPU6050_OK;
}

MPU6050_Status MPU6050_Read_Accel(MPU6050_t *dev)
{
    uint8_t raw[6];
    if (HAL_I2C_Mem_Read(dev->hi2c, dev->dev_address, MPU6050_REG_ACCEL_XOUT_H, 1,
                          raw, 6, dev->i2c_timeout_ms) != HAL_OK)
    {
        return MPU6050_ERR_I2C_READ;
    }
    dev->ax = (float)(int16_t)((raw[0] << 8) | raw[1]) / dev->accel_scale_factor - dev->accel_offset[0];
    dev->ay = (float)(int16_t)((raw[2] << 8) | raw[3]) / dev->accel_scale_factor - dev->accel_offset[1];
    dev->az = (float)(int16_t)((raw[4] << 8) | raw[5]) / dev->accel_scale_factor - dev->accel_offset[2];
    return MPU6050_OK;
}

MPU6050_Status MPU6050_Read_Gyro(MPU6050_t *dev)
{
    uint8_t raw[6];
    if (HAL_I2C_Mem_Read(dev->hi2c, dev->dev_address, MPU6050_REG_GYRO_XOUT_H, 1,
                          raw, 6, dev->i2c_timeout_ms) != HAL_OK)
    {
        return MPU6050_ERR_I2C_READ;
    }
    dev->gx = (float)(int16_t)((raw[0] << 8) | raw[1]) / dev->gyro_scale_factor - dev->gyro_offset[0];
    dev->gy = (float)(int16_t)((raw[2] << 8) | raw[3]) / dev->gyro_scale_factor - dev->gyro_offset[1];
    dev->gz = (float)(int16_t)((raw[4] << 8) | raw[5]) / dev->gyro_scale_factor - dev->gyro_offset[2];
    return MPU6050_OK;
}

MPU6050_Status MPU6050_Read_Temp(MPU6050_t *dev)
{
    uint8_t raw[2];
    if (HAL_I2C_Mem_Read(dev->hi2c, dev->dev_address, MPU6050_REG_TEMP_OUT_H, 1,
                          raw, 2, dev->i2c_timeout_ms) != HAL_OK)
    {
        return MPU6050_ERR_I2C_READ;
    }
    int16_t raw_temp = (int16_t)((raw[0] << 8) | raw[1]);
    dev->temp_c = ((float)raw_temp / 340.0f) + 36.53f;
    return MPU6050_OK;
}

MPU6050_Status MPU6050_ReadAll(MPU6050_t *dev)
{
    uint8_t raw[MPU6050_BURST_LEN];
    if (HAL_I2C_Mem_Read(dev->hi2c, dev->dev_address, MPU6050_REG_ACCEL_XOUT_H, 1,
                          raw, MPU6050_BURST_LEN, dev->i2c_timeout_ms) != HAL_OK)
    {
        return MPU6050_ERR_I2C_READ;
    }
 
    dev->ax = (float)(int16_t)((raw[0] << 8) | raw[1]) / dev->accel_scale_factor - dev->accel_offset[0];
    dev->ay = (float)(int16_t)((raw[2] << 8) | raw[3]) / dev->accel_scale_factor - dev->accel_offset[1];
    dev->az = (float)(int16_t)((raw[4] << 8) | raw[5]) / dev->accel_scale_factor - dev->accel_offset[2];
 
    int16_t raw_temp = (int16_t)((raw[6] << 8) | raw[7]);
    dev->temp_c = ((float)raw_temp / 340.0f) + 36.53f;
 
    dev->gx = (float)(int16_t)((raw[8]  << 8) | raw[9])  / dev->gyro_scale_factor - dev->gyro_offset[0];
    dev->gy = (float)(int16_t)((raw[10] << 8) | raw[11]) / dev->gyro_scale_factor - dev->gyro_offset[1];
    dev->gz = (float)(int16_t)((raw[12] << 8) | raw[13]) / dev->gyro_scale_factor - dev->gyro_offset[2];
 
    return MPU6050_OK;
}

MPU6050_Status MPU6050_Calibrate(MPU6050_t *dev, uint16_t num_samples, float gravity_z)
{
    if (num_samples == 0U)
    {
        return MPU6050_ERR_I2C_READ;
    }
 
    /* Clear any existing offsets so raw readings come through during averaging */
    dev->accel_offset[0] = dev->accel_offset[1] = dev->accel_offset[2] = 0.0f;
    dev->gyro_offset[0]  = dev->gyro_offset[1]  = dev->gyro_offset[2]  = 0.0f;
 
    float sum_ax = 0.0f, sum_ay = 0.0f, sum_az = 0.0f;
    float sum_gx = 0.0f, sum_gy = 0.0f, sum_gz = 0.0f;
 
    for (uint16_t i = 0; i < num_samples; i++)
    {
        MPU6050_Status st = MPU6050_ReadAll(dev);
        if (st != MPU6050_OK)
        {
            return st;
        }
        sum_ax += dev->ax; sum_ay += dev->ay; sum_az += dev->az;
        sum_gx += dev->gx; sum_gy += dev->gy; sum_gz += dev->gz;
        HAL_Delay(2);
    }
 
    dev->accel_offset[0] = sum_ax / (float)num_samples;
    dev->accel_offset[1] = sum_ay / (float)num_samples;
    dev->accel_offset[2] = (sum_az / (float)num_samples) - gravity_z;
 
    dev->gyro_offset[0] = sum_gx / (float)num_samples;
    dev->gyro_offset[1] = sum_gy / (float)num_samples;
    dev->gyro_offset[2] = sum_gz / (float)num_samples;
 
    return MPU6050_OK;
}



void IMU_TransmitGyro(MPU6050_t *dev)
{
    char msg[100];
    int len = snprintf(msg, sizeof(msg),
                        "ax:%.3f ay:%.3f az:%.3f gx:%.2f gy:%.2f gz:%.2f temp:%.1f\r\n",
                        dev->ax, dev->ay, dev->az,
                        dev->gx, dev->gy, dev->gz,
                        dev->temp_c);

    CDC_Transmit_FS((uint8_t *)msg, (uint16_t)len);
}
static void MPU6050_DelayUs(uint32_t us)
{
    /* crude busy-wait; fine for a rare recovery path */
    volatile uint32_t count = us * (SystemCoreClock / 4000000U);
    while (count--) { }
}

void MPU6050_BusRecovery(I2C_HandleTypeDef *hi2c,
                          GPIO_TypeDef *scl_port, uint16_t scl_pin,
                          GPIO_TypeDef *sda_port, uint16_t sda_pin)
{
    HAL_I2C_DeInit(hi2c);

    GPIO_InitTypeDef gpio = {0};
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    gpio.Pin = scl_pin; HAL_GPIO_Init(scl_port, &gpio);
    gpio.Pin = sda_pin; HAL_GPIO_Init(sda_port, &gpio);

    for (int i = 0; i < 9; i++)
    {
        HAL_GPIO_WritePin(scl_port, scl_pin, GPIO_PIN_RESET);
        MPU6050_DelayUs(5);
        HAL_GPIO_WritePin(scl_port, scl_pin, GPIO_PIN_SET);
        MPU6050_DelayUs(5);
    }
    HAL_GPIO_WritePin(sda_port, sda_pin, GPIO_PIN_RESET);
    MPU6050_DelayUs(5);
    HAL_GPIO_WritePin(scl_port, scl_pin, GPIO_PIN_SET);
    MPU6050_DelayUs(5);
    HAL_GPIO_WritePin(sda_port, sda_pin, GPIO_PIN_SET);

    HAL_I2C_Init(hi2c);
}

void GPS_EnableSBAS(UART_HandleTypeDef *huart)
{
    // CFG-SBAS: Enable SBAS with auto-scan
    uint8_t cfg_sbas[] = {
        0xB5, 0x62,       // Sync chars
        0x06, 0x16,       // CFG-SBAS class & ID
        0x08, 0x00,       // Payload length (8 bytes)
        0x01,             // Mode: Enabled
        0x07,             // Usage: Range + Correction + Integrity
        0x03,             // Max SBAS channels
        0x00,             // Reserved
        0x00, 0x00,       // PRN scan mask 1 (auto-scan all)
        0x00, 0x00,       // PRN scan mask 2
        0x29, 0x3D        // Checksum
    };
    
    HAL_UART_Transmit(huart, cfg_sbas, sizeof(cfg_sbas), 100);
    HAL_Delay(50);
    
    // CFG-CFG: Save configuration to permanent memory
    uint8_t cfg_save[] = {
        0xB5, 0x62,       // Sync chars
        0x06, 0x09,       // CFG-CFG class & ID
        0x0D, 0x00,       // Payload length (13 bytes)
        0x00, 0x00,       // Clear mask
        0x00, 0x00,       // Save mask
        0x00, 0x00,       // Load mask
        0xFF, 0xFF,       // Save all configuration sections
        0x00, 0x00,       // 
        0x00, 0x00, 0x00, //
        0x17, 0x31        // Checksum for save command
    };
    
    HAL_UART_Transmit(huart, cfg_save, sizeof(cfg_save), 100);
    HAL_Delay(50);
}
