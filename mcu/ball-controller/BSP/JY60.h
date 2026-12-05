#ifndef __JY60_H
#define __JY60_H

#include "stm32f4xx.h"
#include <stdint.h>

#define JY60_DEFAULT_BAUD      9600U

typedef struct
{
	float ax;
	float ay;
	float az;
	float gx;
	float gy;
	float gz;
	float roll;
	float pitch;
	float yaw;
	float temp;
	uint32_t frame_count;
	uint8_t acc_valid;
	uint8_t gyro_valid;
	uint8_t angle_valid;
} JY60_DataTypeDef;

void JY60_Init(uint32_t baud);
void JY60_ReceiveByte(uint8_t data);
void JY60_GetData(JY60_DataTypeDef *data);
uint8_t JY60_AngleIsValid(void);

#endif
