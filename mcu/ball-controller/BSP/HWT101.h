#ifndef __HWT101_H
#define __HWT101_H

#include "stm32f4xx.h"                  // Device header
#include <string.h>
#include <stdio.h>
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "misc.h"
#include "wit_c_sdk.h"
#include "UART2.h"
void delay_H_us(uint32_t us);
void delay_H_ms(uint32_t ms);
void delay_H_s(uint32_t s);


void HWT101_Init(void);
static void CmdProcess(void);
static void AutoScanSensor(void);
static void SensorUartSend(uint8_t *p_data, uint32_t uiSize);
static void SensorDataUpdata(uint32_t uiReg, uint32_t uiRegNum);
static void Delayms(uint16_t ucMs);

#endif

