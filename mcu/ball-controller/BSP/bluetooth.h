#ifndef __BLUETOOTH_H
#define __BLUETOOTH_H

#include "stm32f4xx.h"
#include <stdint.h>

#define BT_FRAME_TYPE_ENCODER   0x01U
#define BT_FRAME_TYPE_YAW       0x02U

void Bluetooth_Init(void);
void Bluetooth_SendTestByte(uint8_t data);
uint8_t Bluetooth_GetReceivedByte(uint8_t *data);
uint8_t Bluetooth_GetReceivedWord(uint16_t *data);
uint32_t Bluetooth_GetRxCount(void);
uint8_t Bluetooth_GetProgressPulse(uint16_t *pulse);
uint16_t Bluetooth_GetLastProgressPulse(void);
uint8_t Bluetooth_GetCarYawRaw(uint16_t *yaw_raw);
uint16_t Bluetooth_GetLastCarYawRaw(void);
uint32_t Bluetooth_GetFrameCount(void);
uint32_t Bluetooth_GetEncoderFrameCount(void);
uint32_t Bluetooth_GetYawFrameCount(void);

#endif
