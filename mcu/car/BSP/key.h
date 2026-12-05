// key.h
#ifndef __KEY_H
#define __KEY_H

#include "stm32f4xx.h"

void Key_Init(void);
uint8_t Key1_IsPressed(void);
uint8_t Key2_IsPressed(void);
uint8_t Key3_IsPressed(void);
uint8_t Key4_IsPressed(void);

#endif
