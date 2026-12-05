#include "bluetooth.h"

#define BT_FRAME_HEADER_1  0xAAU
#define BT_FRAME_HEADER_2  0x55U
#define BT_FRAME_SIZE      6U
#define BT_BAUDRATE        115200U

static volatile uint16_t bt_progress_pulse = 0;
static volatile uint16_t bt_car_yaw_raw = 0;
static volatile uint8_t bt_encoder_new_frame = 0;
static volatile uint8_t bt_yaw_new_frame = 0;
static volatile uint32_t bt_frame_count = 0;
static volatile uint32_t bt_encoder_frame_count = 0;
static volatile uint32_t bt_yaw_frame_count = 0;
static volatile uint8_t bt_rx_byte = 0;
static volatile uint8_t bt_rx_new = 0;
static volatile uint32_t bt_rx_count = 0;

void Bluetooth_Init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef nvic;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

    GPIO_PinAFConfig(GPIOB, GPIO_PinSource10, GPIO_AF_USART3);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource11, GPIO_AF_USART3);

    gpio.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOB, &gpio);

    usart.USART_BaudRate = BT_BAUDRATE;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART3, &usart);

    USART_ClearITPendingBit(USART3, USART_IT_RXNE);
    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART3, ENABLE);

    nvic.NVIC_IRQChannel = USART3_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 2;
    nvic.NVIC_IRQChannelSubPriority = 1;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);
}

static void Bluetooth_SendByte(uint8_t data)
{
    while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART3, data);
}

void Bluetooth_SendTestByte(uint8_t data)
{
    Bluetooth_SendByte(data);
}

uint8_t Bluetooth_GetReceivedByte(uint8_t *data)
{
    if (bt_rx_new == 0U)
    {
        return 0U;
    }

    __disable_irq();
    if (data != 0)
    {
        *data = bt_rx_byte;
    }
    bt_rx_new = 0U;
    __enable_irq();

    return 1U;
}

uint32_t Bluetooth_GetRxCount(void)
{
    return bt_rx_count;
}

uint8_t Bluetooth_GetReceivedWord(uint16_t *data)
{
    return Bluetooth_GetProgressPulse(data);
}

uint8_t Bluetooth_GetProgressPulse(uint16_t *pulse)
{
    if (bt_encoder_new_frame == 0U)
    {
        return 0U;
    }

    __disable_irq();
    if (pulse != 0)
    {
        *pulse = bt_progress_pulse;
    }
    bt_encoder_new_frame = 0U;
    __enable_irq();

    return 1U;
}

uint16_t Bluetooth_GetLastProgressPulse(void)
{
    return bt_progress_pulse;
}

uint8_t Bluetooth_GetCarYawRaw(uint16_t *yaw_raw)
{
    if (bt_yaw_new_frame == 0U)
    {
        return 0U;
    }

    __disable_irq();
    if (yaw_raw != 0)
    {
        *yaw_raw = bt_car_yaw_raw;
    }
    bt_yaw_new_frame = 0U;
    __enable_irq();

    return 1U;
}

uint16_t Bluetooth_GetLastCarYawRaw(void)
{
    return bt_car_yaw_raw;
}

uint32_t Bluetooth_GetFrameCount(void)
{
    return bt_frame_count;
}

uint32_t Bluetooth_GetEncoderFrameCount(void)
{
    return bt_encoder_frame_count;
}

uint32_t Bluetooth_GetYawFrameCount(void)
{
    return bt_yaw_frame_count;
}

__weak void USART3_IRQHandler(void)
{
    static uint8_t frame[BT_FRAME_SIZE] = {0};
    static uint8_t index = 0;
    uint8_t data;
    uint8_t checksum;
    uint16_t value;

    if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
    {
        data = (uint8_t)USART_ReceiveData(USART3);
        bt_rx_byte = data;
        bt_rx_new = 1U;
        bt_rx_count++;

        if (index == 0U)
        {
            if (data != BT_FRAME_HEADER_1)
            {
                return;
            }
        }
        else if (index == 1U)
        {
            if (data != BT_FRAME_HEADER_2)
            {
                index = 0U;
                return;
            }
        }

        frame[index++] = data;
        if (index >= BT_FRAME_SIZE)
        {
            checksum = (uint8_t)(frame[0] ^ frame[1] ^ frame[2] ^ frame[3] ^ frame[4]);
            if (checksum == frame[5])
            {
                value = ((uint16_t)frame[3] << 8) | frame[4];
                bt_frame_count++;
                if (frame[2] == BT_FRAME_TYPE_ENCODER)
                {
                    bt_progress_pulse = value;
                    bt_encoder_new_frame = 1U;
                    bt_encoder_frame_count++;
                }
                else if (frame[2] == BT_FRAME_TYPE_YAW)
                {
                    bt_car_yaw_raw = value;
                    bt_yaw_new_frame = 1U;
                    bt_yaw_frame_count++;
                }
            }
            index = 0U;
        }

        USART_ClearITPendingBit(USART3, USART_IT_RXNE);
    }
}
