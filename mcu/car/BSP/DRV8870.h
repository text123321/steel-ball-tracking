#ifndef __DRV8870_H
#define __DRV8870_H

#include "stm32f4xx.h"

/*
 * TB6612FNG wiring used by this board.
 * The file name is kept for compatibility with the existing project.
 *
 * AIN1: PA6
 * AIN2: PA7
 * PWMA: PC6 / TIM8_CH1
 *
 * BIN1: PB0
 * BIN2: PB1
 * PWMB: PC7 / TIM8_CH2
 *
 * STBY is tied to 3.3V.
 */

void Motor_Init(void);
void Motor_Set(int16_t speedA, int16_t speedB);
int16_t Motor_GetSpeedA(void);
int16_t Motor_GetSpeedB(void);
void Car_TurnLeft_Spin(uint16_t speed);
void Car_TurnRight_Spin(uint16_t speed);
void Motor_Stop(void);

#endif
