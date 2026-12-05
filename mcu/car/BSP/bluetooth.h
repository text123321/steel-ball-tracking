#ifndef __BLUETOOTH_H
#define __BLUETOOTH_H

#include "stm32f4xx.h"

extern int USART3_daba_flag;

void Bluetooth_Init(void);
void USART3_Init(void);
void USART3_IRQHandler(void);
void USART3_SendByte(uint8_t Byte);
void USART3_SendString(char *str);
void USART3_Printf(char *fmt, ...);

#endif
