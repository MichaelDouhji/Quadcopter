#ifndef MPU6050_H
#define MPU6050_H


#include "main.h"

#define MPU6050_REG_SMPLRT_DIV    0x19 // sample rate divider
#define MPU6050_REG_CONFIG        0x1A //  low-pass filter
#define MPU6050_REG_GYRO_CONFIG   0x1B // Gyroscope max angular rate
#define MPU6050_REG_ACCEL_CONFIG  0x1C // Gyroscope max acceleration
#define MPU6050_REG_ACCEL_XOUT_H  0x3B 
#define MPU6050_REG_TEMP_OUT_H    0x41
#define MPU6050_REG_GYRO_XOUT_H   0x43
#define MPU6050_REG_PWR_MGMT_1    0x6B // power management 
#define MPU6050_REG_WHO_AM_I      0x75 // w

#define MPU6050_BURST_LEN         14U

#define MPU6050_ADDR_AD0_LOW      (0x68U << 1)
#define MPU6050_ADDR_AD0_HIGH     (0x69U << 1)


typedef enum {
    MPU6050_ACCEL_2G  = 0x00,
    MPU6050_ACCEL_4G  = 0x08,
    MPU6050_ACCEL_8G  = 0x10,
    MPU6050_ACCEL_16G = 0x18
} MPU6050_AccelScale;

typedef enum {
    MPU6050_GYRO_250DPS  = 0x00,
    MPU6050_GYRO_500DPS  = 0x08,
    MPU6050_GYRO_1000DPS = 0x10,
    MPU6050_GYRO_2000DPS = 0x18
} MPU6050_GyroScale;

typedef enum {
    MPU6050_DLPF_256HZ = 0x00,
    MPU6050_DLPF_188HZ = 0x01,
    MPU6050_DLPF_98HZ  = 0x02,
    MPU6050_DLPF_42HZ  = 0x03,
    MPU6050_DLPF_20HZ  = 0x04,
    MPU6050_DLPF_10HZ  = 0x05,
    MPU6050_DLPF_5HZ   = 0x06
} MPU6050_DLPF;

typedef enum {
    MPU6050_OK               = 0,
    MPU6050_ERR_NOT_FOUND    = 1,
    MPU6050_ERR_I2C_WRITE    = 2,
    MPU6050_ERR_I2C_READ     = 3
} MPU6050_Status;

typedef struct {
    I2C_HandleTypeDef  *hi2c;
    uint8_t             dev_address;      /* Left-shifted addr, e.g. MPU6050_ADDR_AD0_LOW */
    MPU6050_AccelScale  accel_scale;
    MPU6050_GyroScale   gyro_scale;
    MPU6050_DLPF        dlpf_filter;
    uint8_t             sample_rate_div;  /* Sample Rate = 1kHz / (1 + div), ignored above 188Hz DLPF */
    uint32_t            i2c_timeout_ms;   /* e.g. 100 -- lower this for tighter control loops */
} MPU6050_Config;


typedef struct {
    /* Hardware / config (copied in from MPU6050_Config at init) */
    I2C_HandleTypeDef  *hi2c;
    uint8_t             dev_address;
    uint32_t            i2c_timeout_ms;
 
    /* Live conversion scalers, derived once at init */
    float accel_scale_factor;
    float gyro_scale_factor;
 
    /* Bias offsets applied to every reading (set via MPU6050_Calibrate) */
    float accel_offset[3];
    float gyro_offset[3];
 
    /* Latest converted output */
    float ax, ay, az;   /* g */
    float gx, gy, gz;   /* deg/s */
    float temp_c;        /* degrees Celsius */
} MPU6050_t;


MPU6050_Status MPU6050_Init(MPU6050_t *dev, const MPU6050_Config *cfg);
 
MPU6050_Status MPU6050_ReadAll(MPU6050_t *dev);

MPU6050_Status MPU6050_Read_Accel(MPU6050_t *dev);
MPU6050_Status MPU6050_Read_Gyro(MPU6050_t *dev);
MPU6050_Status MPU6050_Read_Temp(MPU6050_t *dev);

MPU6050_Status MPU6050_SetAccelScale(MPU6050_t *dev, MPU6050_AccelScale scale);
MPU6050_Status MPU6050_SetGyroScale(MPU6050_t *dev, MPU6050_GyroScale scale);

MPU6050_Status MPU6050_Calibrate(MPU6050_t *dev, uint16_t num_samples, float gravity_z);

void MPU6050_BusRecovery(I2C_HandleTypeDef *hi2c,
                          GPIO_TypeDef *scl_port, uint16_t scl_pin,
                          GPIO_TypeDef *sda_port, uint16_t sda_pin);


