#include "openmv.h"

#include "misc.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_usart.h"

#define OPENMV_FRAME_HEADER 0xB3U
#define OPENMV_FRAME_SIZE   7U
#define OPENMV_BAUDRATE     115200U

uint8_t Serial_RxData;
uint8_t Serial_RxFlag;
int cx = 223;  // X 坐标
int cy =312;  // Y 坐标
int l = 0;   // 标志位（flag）
uint8_t data_received_flag = 0;

static uint8_t openmv_rx_buf[OPENMV_FRAME_SIZE] = {0};
static uint8_t openmv_rx_index = 0;


void OpenMV_Init(void)
{
    GPIO_InitTypeDef gpio_init_structure;
    USART_InitTypeDef usart_init_structure;
    NVIC_InitTypeDef nvic_init_structure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

    GPIO_PinAFConfig(GPIOB, GPIO_PinSource10, GPIO_AF_USART3);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource11, GPIO_AF_USART3);

    gpio_init_structure.GPIO_Pin = GPIO_Pin_10;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_AF;
    gpio_init_structure.GPIO_OType = GPIO_OType_PP;
    gpio_init_structure.GPIO_Speed = GPIO_Speed_50MHz;
    gpio_init_structure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOB, &gpio_init_structure);

    gpio_init_structure.GPIO_Pin = GPIO_Pin_11;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_AF;
    gpio_init_structure.GPIO_OType = GPIO_OType_PP;
    gpio_init_structure.GPIO_Speed = GPIO_Speed_50MHz;
    gpio_init_structure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOB, &gpio_init_structure);

    usart_init_structure.USART_BaudRate = OPENMV_BAUDRATE;
    usart_init_structure.USART_WordLength = USART_WordLength_8b;
    usart_init_structure.USART_StopBits = USART_StopBits_1;
    usart_init_structure.USART_Parity = USART_Parity_No;
    usart_init_structure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart_init_structure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART3, &usart_init_structure);

    USART_ClearFlag(USART3, USART_FLAG_TC);
    USART_ClearITPendingBit(USART3, USART_IT_RXNE);
    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART3, ENABLE);

    nvic_init_structure.NVIC_IRQChannel = USART3_IRQn;
    nvic_init_structure.NVIC_IRQChannelPreemptionPriority = 2;
    nvic_init_structure.NVIC_IRQChannelSubPriority = 0;
    nvic_init_structure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic_init_structure);

    openmv_rx_index = 0;
    data_received_flag = 0;
}

uint16_t combineInt(uint8_t highBits, uint8_t lowBits)
{
    return ((uint16_t)highBits << 8) | lowBits;
}

//uint8_t OpenMV_ReadFrame(uint16_t *frame_cx, uint8_t *frame_cy, uint8_t *frame_flag)
//{
//    if (data_received_flag == 0U)
//    {
//        return 0U;
//    }

//    if (frame_cx != 0)
//    {
//        *frame_cx = (uint16_t)cx;
//    }

//    if (frame_cy != 0)
//    {
//        *frame_cy = (uint8_t)cy;
//    }

//    if (frame_flag != 0)
//    {
//        *frame_flag = (uint8_t)l;
//    }

//    data_received_flag = 0U;
//    return 1U;
//}

//void OpenMV_SendFrame(uint16_t frame_cx, uint8_t frame_cy, uint8_t frame_flag)
//{
//    uint8_t tx_buf[OPENMV_FRAME_SIZE];

//    tx_buf[0] = OPENMV_FRAME_HEADER;
//    tx_buf[1] = OPENMV_FRAME_HEADER;
//    tx_buf[2] = (uint8_t)(frame_cx >> 8);
//    tx_buf[3] = (uint8_t)(frame_cx & 0xFFU);
//    tx_buf[4] = frame_cy;
//    tx_buf[5] = frame_flag;
//    tx_buf[6] = tx_buf[2] ^ tx_buf[3] ^ tx_buf[4] ^ tx_buf[5];

//    OpenMV_SendBuffer(tx_buf, OPENMV_FRAME_SIZE);
//}

//void OpenMV_SendByte(uint8_t byte)
//{
//    while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET)
//    {
//    }

//    USART_SendData(USART3, byte);
//}

//void OpenMV_SendBuffer(const uint8_t *data, uint16_t size)
//{
//    uint16_t i;

//    for (i = 0; i < size; ++i)
//    {
//        OpenMV_SendByte(data[i]);
//    }

//    while (USART_GetFlagStatus(USART3, USART_FLAG_TC) == RESET)
//    {
//    }
//}



int P;
void USART3_IRQHandler(void)
{
    
    static uint8_t rebuf[8] = {0};
    static uint8_t i = 0;

    if(USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
    {
        rebuf[i++] = (uint8_t)USART_ReceiveData(USART3);
		P = rebuf[0];
        if(i == 1 && rebuf[0] != 0xB3)
        {
            i = 0;
        }
        else if(i == 2 && rebuf[1] != 0xB3)
        {
            i = 0;
        }
        else if(i >= 7)
        {
            cx = combineInt(rebuf[2], rebuf[3]);
            cy = combineInt(rebuf[4], rebuf[5]);
            l  = rebuf[6];

            data_received_flag = 1;
            i = 0;
        }
    }


}

void Serial_SendByte(uint8_t Byte)
{
    USART_SendData(USART3, Byte);       // 向数据寄存器写入数据
    while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET);  // 等待发送完成
}

// 发送字符串
void Serial_SendString(char *str)
{
    while(*str)
    {
        Serial_SendByte(*str++);
    }
}

// 打印接收到的数据
void Serial_PrintReceivedData(void)
{
    char buf[64];
    sprintf(buf, "cx=%d, cy=%d, l=%d\r\n", cx, cy, l);
    Serial_SendString(buf);
}
