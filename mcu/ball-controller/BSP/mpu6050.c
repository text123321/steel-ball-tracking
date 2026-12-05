#include "mpu6050.h"
#include "delay.h"
#include "soft_i2c.h"

uint8_t MPU_Write_Len(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *buf)
{
    uint8_t i;

    _bsp_analog_i2c_start();
    _bsp_analog_i2c_send_byte_nask((uint8_t)(addr << 1));
    if(_bsp_analog_i2c_wait_ack())
    {
        return 1;
    }

    _bsp_analog_i2c_send_byte_nask(reg);
    if(_bsp_analog_i2c_wait_ack())
    {
        return 1;
    }

    for(i = 0; i < len; i++)
    {
        _bsp_analog_i2c_send_byte_nask(buf[i]);
        if(_bsp_analog_i2c_wait_ack())
        {
            return 1;
        }
    }

    _bsp_analog_i2c_stop();
    return 0;
}

uint8_t MPU_Read_Len(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *buf)
{
    uint8_t i;

    if((len == 0) || (buf == 0))
    {
        return 1;
    }

    _bsp_analog_i2c_start();
    _bsp_analog_i2c_send_byte_nask((uint8_t)(addr << 1));
    if(_bsp_analog_i2c_wait_ack())
    {
        return 1;
    }

    _bsp_analog_i2c_send_byte_nask(reg);
    if(_bsp_analog_i2c_wait_ack())
    {
        return 1;
    }

    _bsp_analog_i2c_start();
    _bsp_analog_i2c_send_byte_nask((uint8_t)((addr << 1) | I2C_RD));
    if(_bsp_analog_i2c_wait_ack())
    {
        return 1;
    }

    for(i = 0; i < len; i++)
    {
        buf[i] = _bsp_analog_i2c_read_byte();
        if(i == (uint8_t)(len - 1))
        {
            _bsp_analog_i2c_nack();
        }
        else
        {
            _bsp_analog_i2c_ack();
        }
    }

    _bsp_analog_i2c_stop();
    return 0;
}

uint8_t MPU_Write_Byte(uint8_t reg, uint8_t data)
{
    return MPU_Write_Len(MPU_ADDR, reg, 1, &data);
}

uint8_t MPU_Read_Byte(uint8_t reg)
{
    uint8_t res = 0;

    (void)MPU_Read_Len(MPU_ADDR, reg, 1, &res);
    return res;
}

uint8_t MPU_Set_Gyro_Fsr(uint8_t fsr)
{
    return MPU_Write_Byte(MPU_GYRO_CFG_REG, (uint8_t)(fsr << 3));
}

uint8_t MPU_Set_Accel_Fsr(uint8_t fsr)
{
    return MPU_Write_Byte(MPU_ACCEL_CFG_REG, (uint8_t)(fsr << 3));
}

uint8_t MPU_Set_LPF(uint16_t lpf)
{
    uint8_t data;

    if(lpf >= 188) data = 1;
    else if(lpf >= 98) data = 2;
    else if(lpf >= 42) data = 3;
    else if(lpf >= 20) data = 4;
    else if(lpf >= 10) data = 5;
    else data = 6;

    return MPU_Write_Byte(MPU_CFG_REG, data);
}

uint8_t MPU_Set_Rate(uint16_t rate)
{
    uint8_t data;

    if(rate > 1000) rate = 1000;
    if(rate < 4) rate = 4;

    data = (uint8_t)(1000 / rate - 1);
    if(MPU_Write_Byte(MPU_SAMPLE_RATE_REG, data))
    {
        return 1;
    }

    return MPU_Set_LPF((uint16_t)(rate / 2));
}

uint8_t MPU_Init(void)
{
    uint8_t res;

    bsp_analog_i2c_init();
    delay_ms(100);

    MPU_Write_Byte(MPU_PWR_MGMT1_REG, 0X80);
    delay_ms(100);
    MPU_Write_Byte(MPU_PWR_MGMT1_REG, 0X00);
    MPU_Set_Gyro_Fsr(3);
    MPU_Set_Accel_Fsr(0);
    MPU_Set_Rate(100);
    MPU_Write_Byte(MPU_INT_EN_REG, 0X00);
    MPU_Write_Byte(MPU_USER_CTRL_REG, 0X00);
    MPU_Write_Byte(MPU_FIFO_EN_REG, 0X00);
    MPU_Write_Byte(MPU_INTBP_CFG_REG, 0X80);

    res = MPU_Read_Byte(MPU_DEVICE_ID_REG);
    if(res == MPU_ADDR)
    {
        MPU_Write_Byte(MPU_PWR_MGMT1_REG, 0X01);
        MPU_Write_Byte(MPU_PWR_MGMT2_REG, 0X00);
        MPU_Set_Rate(100);
    }
    else
    {
        return 1;
    }

    delay_ms(50);
    return 0;
}

short MPU_Get_Temperature(void)
{
    uint8_t buf[2];
    short raw;
    float temp;

    MPU_Read_Len(MPU_ADDR, MPU_TEMP_OUTH_REG, 2, buf);
    raw = (short)(((uint16_t)buf[0] << 8) | buf[1]);
    temp = 36.53f + ((float)raw) / 340.0f;

    return (short)(temp * 100.0f);
}

uint8_t MPU_Get_Gyroscope(short *gx, short *gy, short *gz)
{
    uint8_t buf[6];
    uint8_t res;

    res = MPU_Read_Len(MPU_ADDR, MPU_GYRO_XOUTH_REG, 6, buf);
    if(res == 0)
    {
        *gx = (short)(((uint16_t)buf[0] << 8) | buf[1]);
        *gy = (short)(((uint16_t)buf[2] << 8) | buf[3]);
        *gz = (short)(((uint16_t)buf[4] << 8) | buf[5]);
    }

    return res;
}

uint8_t MPU_Get_Accelerometer(short *ax, short *ay, short *az)
{
    uint8_t buf[6];
    uint8_t res;

    res = MPU_Read_Len(MPU_ADDR, MPU_ACCEL_XOUTH_REG, 6, buf);
    if(res == 0)
    {
        *ax = (short)(((uint16_t)buf[0] << 8) | buf[1]);
        *ay = (short)(((uint16_t)buf[2] << 8) | buf[3]);
        *az = (short)(((uint16_t)buf[4] << 8) | buf[5]);
    }

    return res;
}

uint8_t MPU6050_Get_Data(short *ax, short *ay, short *az, short *gx, short *gy, short *gz)
{
    uint8_t buf[14];
    uint8_t res;

    res = MPU_Read_Len(MPU_ADDR, MPU_ACCEL_XOUTH_REG, 14, buf);
    if(res == 0)
    {
        *ax = (short)(((uint16_t)buf[0] << 8) | buf[1]);
        *ay = (short)(((uint16_t)buf[2] << 8) | buf[3]);
        *az = (short)(((uint16_t)buf[4] << 8) | buf[5]);
        *gx = (short)(((uint16_t)buf[8] << 8) | buf[9]);
        *gy = (short)(((uint16_t)buf[10] << 8) | buf[11]);
        *gz = (short)(((uint16_t)buf[12] << 8) | buf[13]);
    }

    return res;
}
