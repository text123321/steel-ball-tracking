#ifndef __ENCODER_H
#define __ENCODER_H

#include "stm32f4xx.h"

void Encoder_TIM3_Init(void);
void Encoder_TIM4_Init(void);
void Encoder_Init(void);

int16_t Read_Speed(uint8_t TIMX);

#endif
