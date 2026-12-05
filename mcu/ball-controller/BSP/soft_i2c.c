#include "stm32f4xx.h"
#include "soft_i2c.h"

#define I2C_SCL_PIN     GPIO_Pin_10
#define I2C_SDA_PIN     GPIO_Pin_11
#define I2C_GPIO_PORT   GPIOC
#define I2C_GPIO_CLK    RCC_AHB1Periph_GPIOC

/* I2C bit-bang pin operations */
#define _i2c_read_sda()        ((I2C_GPIO_PORT->IDR & I2C_SDA_PIN) ? 1 : 0)
#define _i2c_sda_high()        GPIO_SetBits(I2C_GPIO_PORT, I2C_SDA_PIN)
#define _i2c_sda_low()         GPIO_ResetBits(I2C_GPIO_PORT, I2C_SDA_PIN)
#define _i2c_scl_high()        GPIO_SetBits(I2C_GPIO_PORT, I2C_SCL_PIN)
#define _i2c_scl_low()         GPIO_ResetBits(I2C_GPIO_PORT, I2C_SCL_PIN)

/**********************************************************************************************
 * ?    ?:static void I2C_GPIO_Configuration(void)
 * Function: configure GPIO as open-drain software I2C pins
 *********************************************************************************************/
static void I2C_GPIO_Configuration(void)
{
    GPIO_InitTypeDef GPIO_InitStruct;

    /* Enable GPIO clock */
    RCC_AHB1PeriphClockCmd(I2C_GPIO_CLK, ENABLE);

    /* Open-drain output with pull-up for software I2C */
    GPIO_InitStruct.GPIO_Pin   = I2C_SCL_PIN | I2C_SDA_PIN;
    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_OUT;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_OD;
    GPIO_InitStruct.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(I2C_GPIO_PORT, &GPIO_InitStruct);

    /* Release bus */
    _i2c_sda_high();
    _i2c_scl_high();
    _bsp_analog_i2c_stop();
}

/* Configure SDA as output */
void _i2c_sda_out(void)
{
    GPIO_InitTypeDef GPIO_InitStruct;

    GPIO_InitStruct.GPIO_Pin   = I2C_SDA_PIN;
    GPIO_InitStruct.GPIO_Mode  = GPIO_Mode_OUT;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_OD;
    GPIO_InitStruct.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(I2C_GPIO_PORT, &GPIO_InitStruct);
}

/* Configure SDA as input */
void _i2c_sda_in(void)
{
    GPIO_InitTypeDef GPIO_InitStruct;

    GPIO_InitStruct.GPIO_Pin  = I2C_SDA_PIN;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_IN;
    GPIO_InitStruct.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(I2C_GPIO_PORT, &GPIO_InitStruct);
}

/* I2C timing delay */
static void _analog_i2c_delay(void)
{
    uint8_t i;
    for(i = 0; i < 10; i++);
}

/* I2C start condition */
void _bsp_analog_i2c_start(void)
{
    _i2c_sda_out();
    _i2c_sda_high();
    _analog_i2c_delay();
    _i2c_scl_high();
    _analog_i2c_delay();
    _i2c_sda_low();
    _analog_i2c_delay();
    _i2c_scl_low();
    _analog_i2c_delay();
}

/* I2C stop condition */
void _bsp_analog_i2c_stop(void)
{
    _i2c_sda_out();
    _i2c_scl_low();
    _i2c_sda_low();
    _analog_i2c_delay();
    _i2c_scl_high();
    _analog_i2c_delay();
    _i2c_sda_high();
    _analog_i2c_delay();
}

/* Wait for ACK */
uint8_t _bsp_analog_i2c_wait_ack(void)
{
    uint32_t timeout = 0;

    _i2c_scl_low();
    _i2c_sda_high();
    _i2c_sda_in();
    _analog_i2c_delay();
    _i2c_scl_high();
    _analog_i2c_delay();

    while(_i2c_read_sda())
    {
        timeout++;
        if(timeout > 100)
        {
            _bsp_analog_i2c_stop();
            return 1;
        }
    }

    _i2c_scl_low();
    _analog_i2c_delay();
    return 0;
}

/* Send ACK */
void _bsp_analog_i2c_ack(void)
{
    _i2c_sda_out();
    _i2c_scl_low();
    _i2c_sda_high();
    _analog_i2c_delay();
    _i2c_sda_low();
    _analog_i2c_delay();
    _i2c_scl_high();
    _analog_i2c_delay();
    _i2c_scl_low();
    _analog_i2c_delay();
    _i2c_sda_high();
}

/* Send NACK */
void _bsp_analog_i2c_nack(void)
{
    _i2c_scl_low();
    _i2c_sda_out();
    _i2c_sda_high();
    _analog_i2c_delay();
    _i2c_scl_high();
    _analog_i2c_delay();
    _i2c_scl_low();
    _analog_i2c_delay();
}

/* Send one byte and wait ACK */
void _bsp_analog_i2c_send_byte(uint8_t data)
{
    uint8_t i;
    _i2c_sda_out();
    _i2c_scl_low();

    for(i = 0; i < 8; i++)
    {
        if(data & 0x80)
            _i2c_sda_high();
        else
            _i2c_sda_low();

        data <<= 1;
        _analog_i2c_delay();
        _i2c_scl_high();
        _analog_i2c_delay();
        _i2c_scl_low();
    }
    _bsp_analog_i2c_wait_ack();
}

/* Send one byte without waiting ACK */
void _bsp_analog_i2c_send_byte_nask(uint8_t data)
{
    uint8_t i;
    _i2c_sda_out();
    _i2c_scl_low();

    for(i = 0; i < 8; i++)
    {
        if(data & 0x80)
            _i2c_sda_high();
        else
            _i2c_sda_low();

        data <<= 1;
        _analog_i2c_delay();
        _i2c_scl_high();
        _analog_i2c_delay();
        _i2c_scl_low();
    }
}

/* Read one byte */
uint8_t _bsp_analog_i2c_read_byte(void)
{
    uint8_t i, data = 0;

    _i2c_sda_high();
    _i2c_sda_in();

    for(i = 0; i < 8; i++)
    {
        data <<= 1;
        _i2c_scl_high();
        _analog_i2c_delay();

        if(_i2c_read_sda())
            data++;

        _i2c_scl_low();
        _analog_i2c_delay();
    }
    return data;
}

/* Check I2C device */
uint8_t i2c_CheckDevice(uint8_t _Address)
{
    uint8_t ucAck;

    I2C_GPIO_Configuration();
    _bsp_analog_i2c_start();
    _bsp_analog_i2c_send_byte_nask(_Address | I2C_WR);
    ucAck = _bsp_analog_i2c_wait_ack();
    _bsp_analog_i2c_stop();

    return ucAck;
}

void bsp_analog_i2c_init(void)
{
    I2C_GPIO_Configuration();
}
