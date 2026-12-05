#ifndef __CONTROL_H
#define __CONTROL_H

#include "soft_i2c.h"
#include "gray_detection.h"
#include "nchd12.h"

typedef struct {
	float Target;
	float Actual;
	float Out;
	
	float dir;
	
	float Kp;
	float Ki;
	float Kd;
	
	float Error0;
	float Error1;
	float ErrorInt;
	
	float ErrorInt_Max;
	float ErrorInt_Min;

	float OutMax;
	float OutMin;	
} PID_t;

int16_t Track_Control(float Track_p, float Track_i, float Track_d);

void PID_Update(PID_t *p);
void PID_ErrorInt_Clear(PID_t *p);
void TIM6_Init(void);

#endif
