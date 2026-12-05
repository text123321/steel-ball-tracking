#ifndef __GIMBAL_JY60_COMP_H
#define __GIMBAL_JY60_COMP_H

#include "stm32f4xx.h"
#include <stdint.h>

void Gimbal_JY60Comp_Reset(void);
void Gimbal_JY60Comp_Update(void);
void Gimbal_JY60Cam_Update(void);
float Gimbal_JY60Comp_GetTargetYaw(void);
float Gimbal_JY60Comp_GetErrorYaw(void);
int32_t Gimbal_JY60Comp_GetLastPulse(void);
int32_t Gimbal_JY60Cam_GetErrorX(void);
int32_t Gimbal_JY60Cam_GetErrorY(void);
int32_t Gimbal_JY60Cam_GetPulseX(void);
int32_t Gimbal_JY60Cam_GetPulseY(void);

#endif
