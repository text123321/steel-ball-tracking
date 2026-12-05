#ifndef __CONTROL_H
#define __CONTROL_H

#include "soft_i2c.h"
#include "gray_detection.h"
#include "nchd12.h"


void TIM6_Init(void);

int16_t Track_Control(float Track_p, float Track_i, float Track_d);
float Angle_Turn (float Angle_KP,float Angle_KI,float Angle_KD, float tagetz,float z);

#endif
