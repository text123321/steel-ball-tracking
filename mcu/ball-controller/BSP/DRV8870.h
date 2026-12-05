#ifndef __DRV8870_H
#define __DRV8870_H

#include "stm32f4xx.h"

// ????
#define IN1_A  GPIO_Pin_6   // PA6 - ??A
#define IN2_A  GPIO_Pin_7   // PA7 - ??A
#define IN1_B  GPIO_Pin_0   // PB0 - ??B
#define IN2_B  GPIO_Pin_1   // PB1 - ??B

// ????
void Motor_Init(void);                       // ???
void Motor_Set(int16_t speedA, int16_t speedB);  // ?????? -1000~1000
void Motor_Stop(void);                       // ????

#endif

