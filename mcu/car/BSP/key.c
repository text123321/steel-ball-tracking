// key.c
#include "key.h"
#include "delay.h"

// KEY1-KEY4: PE2-PE5, active low.
#define KEY1_PORT   GPIOE
#define KEY1_PIN    GPIO_Pin_2

#define KEY2_PORT   GPIOE
#define KEY2_PIN    GPIO_Pin_3

#define KEY3_PORT   GPIOE
#define KEY3_PIN    GPIO_Pin_4

#define KEY4_PORT   GPIOE
#define KEY4_PIN    GPIO_Pin_5

void Key_Init(void) {
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);

    // ???????
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IN;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;

    GPIO_InitStructure.GPIO_Pin = KEY1_PIN;
    GPIO_Init(KEY1_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = KEY3_PIN;
    GPIO_Init(KEY3_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = KEY4_PIN;
    GPIO_Init(KEY4_PORT, &GPIO_InitStructure);
}

// ?????????(???,????1,??0)
uint8_t Key1_IsPressed(void) {
    if (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == 0) { // ??????
        delay_ms(20);                                       // ????
        if (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == 0) {
            while (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == 0); // ????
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

uint8_t Key4_IsPressed(void) {
    if (GPIO_ReadInputDataBit(KEY4_PORT, KEY4_PIN) == 0) {
        delay_ms(20);
        if (GPIO_ReadInputDataBit(KEY4_PORT, KEY4_PIN) == 0) {
            while (GPIO_ReadInputDataBit(KEY4_PORT, KEY4_PIN) == 0);
            return 1;
        }
    }
    return 0;
}
