// key.c
#include "key.h"
#include "delay.h"

// KEY1: PD0, KEY2: PD1, KEY3: PD3
#define KEY1_PORT   GPIOD
#define KEY1_PIN    GPIO_Pin_0

#define KEY2_PORT   GPIOD
#define KEY2_PIN    GPIO_Pin_1

#define KEY3_PORT   GPIOD
#define KEY3_PIN    GPIO_Pin_3

void Key_Init(void) {
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);

    // Active-low keys with internal pull-up.
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IN;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;

    GPIO_InitStructure.GPIO_Pin = KEY1_PIN | KEY2_PIN | KEY3_PIN;
    GPIO_Init(GPIOD, &GPIO_InitStructure);
}

// Debounced active-low key reads: pressed returns 1, released returns 0.
uint8_t Key1_IsPressed(void) {
    if (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == 0) {
        delay_ms(20);
        if (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == 0) {
            while (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == 0);
            return 1;
        }
    }
    return 0;
}

uint8_t Key2_IsPressed(void) {
    if (GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN) == 0) {
        delay_ms(20);
        if (GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN) == 0) {
            while (GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN) == 0);
            return 1;
        }
    }
    return 0;
}

uint8_t Key3_IsPressed(void) {
    if (GPIO_ReadInputDataBit(KEY3_PORT, KEY3_PIN) == 0) {
        delay_ms(20);
        if (GPIO_ReadInputDataBit(KEY3_PORT, KEY3_PIN) == 0) {
            while (GPIO_ReadInputDataBit(KEY3_PORT, KEY3_PIN) == 0);
            return 1;
        }
    }
    return 0;
}


