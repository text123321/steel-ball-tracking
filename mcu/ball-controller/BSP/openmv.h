#ifndef __OPENMV_H
#define __OPENMV_H

#include "stm32f4xx.h"
#include <stdint.h>

extern int cx;
extern int cy;
extern int l;
extern uint8_t data_received_flag;

void OpenMV_Init(void);
uint8_t OpenMV_ReadFrame(uint16_t *frame_cx, uint8_t *frame_cy, uint8_t *frame_flag);
void OpenMV_SendFrame(uint16_t frame_cx, uint8_t frame_cy, uint8_t frame_flag);
void OpenMV_SendByte(uint8_t byte);
void OpenMV_SendBuffer(const uint8_t *data, uint16_t size);
void OpenMV_SendString(const char *str);
static void OpenMV_ParseByte(uint8_t byte);
void USART3_IRQHandler(void);
void Serial_SendByte(uint8_t Byte);
void Serial_SendString(char *str);
void Serial_PrintReceivedData(void);
uint16_t combineInt(uint8_t highBits, uint8_t lowBits);

#endif
