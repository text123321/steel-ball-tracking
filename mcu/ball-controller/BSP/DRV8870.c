// DRV8870.c
#include "DRV8870.h"

static int16_t spdA = 0, spdB = 0;

// ??PWM??
static void Refresh(void)
{
    uint16_t pwmA = (spdA > 0 ? spdA : -spdA) * 99 / 1000;
    uint16_t pwmB = (spdB > 0 ? spdB : -spdB) * 99 / 1000;
    
    // ??A??
    if (spdA > 0) {
        TIM_SetCompare1(TIM3, pwmA);
        TIM_SetCompare2(TIM3, 0);
    } else if (spdA < 0) {
        TIM_SetCompare1(TIM3, 0);
        TIM_SetCompare2(TIM3, pwmA);
    } else {
        TIM_SetCompare1(TIM3, 99);
        TIM_SetCompare2(TIM3, 99);
    }
    
    // ??B??
    if (spdB > 0) {
        TIM_SetCompare3(TIM3, pwmB);
        TIM_SetCompare4(TIM3, 0);
    } else if (spdB < 0) {
        TIM_SetCompare3(TIM3, 0);
        TIM_SetCompare4(TIM3, pwmB);
    } else {
        TIM_SetCompare3(TIM3, 99);
        TIM_SetCompare4(TIM3, 99);
    }
}

// ????? - PWM??20kHz
void Motor_Init(void)
{
    // ????
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    
    // ??GPIO
    GPIO_InitTypeDef gpio;
    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
    
    gpio.GPIO_Pin = IN1_A | IN2_A;
    GPIO_Init(GPIOA, &gpio);
    
    gpio.GPIO_Pin = IN1_B | IN2_B;
    GPIO_Init(GPIOB, &gpio);
    
    // ??????
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource6, GPIO_AF_TIM3);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource7, GPIO_AF_TIM3);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource0, GPIO_AF_TIM3);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource1, GPIO_AF_TIM3);
    
    // ????? - 20kHz PWM
    // TIM3??APB1?,????42MHz
    // ??:42,000,000 / (????+1) / (?????+1) = 20,000
    // ??:????=41,?????=49 ? 42M/42/50 = 20kHz,???50?
    TIM_TimeBaseInitTypeDef tim;
    tim.TIM_Prescaler = 42 - 1;      // 42??,??1MHz????
    tim.TIM_CounterMode = TIM_CounterMode_Up;
    tim.TIM_Period = 50 - 1;         // 50?????,20kHz PWM
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    tim.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM3, &tim);
    
    // ??PWM??
    TIM_OCInitTypeDef oc;
    oc.TIM_OCMode = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_OCPolarity = TIM_OCPolarity_High;
    oc.TIM_Pulse = 0;
    
    TIM_OC1Init(TIM3, &oc);
    TIM_OC2Init(TIM3, &oc);
    TIM_OC3Init(TIM3, &oc);
    TIM_OC4Init(TIM3, &oc);
    
    // ?????
    TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(TIM3, TIM_OCPreload_Enable);
    
    // ?????????
    TIM_ARRPreloadConfig(TIM3, ENABLE);
    
    // ?????
    TIM_Cmd(TIM3, ENABLE);
}

// ?????? (-1000 ~ 1000)
void Motor_Set(int16_t speedA, int16_t speedB)
{
    // ????
    if (speedA > 1000) speedA = 1000;
    if (speedA < -1000) speedA = -1000;
    if (speedB > 1000) speedB = 1000;
    if (speedB < -1000) speedB = -1000;
    
    spdA = speedA;
    spdB = speedB;
    Refresh();
}

// ????
void Motor_Stop(void)
{
    spdA = 0;
    spdB = 0;
    Refresh();
}
