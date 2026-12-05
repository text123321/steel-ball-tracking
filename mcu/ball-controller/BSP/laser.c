#include <stm32f4xx.h>
#include "laser.h"

#define LASER_GPIO_PORT        GPIOE
#define LASER_GPIO_CLK         RCC_AHB1Periph_GPIOE
#define LASER_GPIO_PIN         GPIO_Pin_1

#define LASER_TIMER_MODE_IDLE  0U
#define LASER_TIMER_MODE_DELAY 1U
#define LASER_TIMER_MODE_PULSE 2U

static volatile uint8_t Laser_DelayElapsed  = 0;
static volatile uint8_t Laser_TimerRunning  = 0;
static volatile uint8_t Laser_TimerMode     = LASER_TIMER_MODE_IDLE;
static volatile uint8_t Laser_PulseActive   = 0;
static volatile uint8_t Laser_PulseFinished = 0;

void Laser_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_AHB1PeriphClockCmd(LASER_GPIO_CLK, ENABLE);

    gpio.GPIO_Pin = LASER_GPIO_PIN;
    gpio.GPIO_Mode = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(LASER_GPIO_PORT, &gpio);

    Laser_Off();
}

void Laser_On(void)
{
    GPIO_ResetBits(LASER_GPIO_PORT, LASER_GPIO_PIN);
}

void Laser_Off(void)
{
    GPIO_SetBits(LASER_GPIO_PORT, LASER_GPIO_PIN);
}

void Laser_Toggle(void)
{
    GPIO_ToggleBits(LASER_GPIO_PORT, LASER_GPIO_PIN);
}

uint8_t Laser_GetState(void)
{
    return (GPIO_ReadOutputDataBit(LASER_GPIO_PORT, LASER_GPIO_PIN) == Bit_SET) ? 1U : 0U;
}

void Laser_TimerInit(void)
{
    TIM_TimeBaseInitTypeDef tim;
    NVIC_InitTypeDef nvic;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    TIM_Cmd(TIM2, DISABLE);
    TIM_DeInit(TIM2);

    tim.TIM_Prescaler = LASER_TIMER_PSC;
    tim.TIM_CounterMode = TIM_CounterMode_Up;
    tim.TIM_Period = LASER_DELAY_TIMER_ARR;
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    tim.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM2, &tim);

    TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
    TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);

    nvic.NVIC_IRQChannel = TIM2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 3;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    Laser_TimerStop();
}

void Laser_TimerStart(void)
{
    if ((Laser_TimerRunning != 0U) || (Laser_PulseFinished != 0U))
    {
        return;
    }

    Laser_Off();
    Laser_TimerMode = LASER_TIMER_MODE_DELAY;
    Laser_DelayElapsed = 0;
    Laser_PulseActive = 0;
    Laser_PulseFinished = 0;
    Laser_TimerRunning = 1;

    TIM_Cmd(TIM2, DISABLE);
    TIM_SetAutoreload(TIM2, LASER_DELAY_TIMER_ARR);
    TIM_SetCounter(TIM2, 0);
    TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
    TIM_Cmd(TIM2, ENABLE);
}

void Laser_TimerStop(void)
{
    TIM_Cmd(TIM2, DISABLE);
    TIM_SetCounter(TIM2, 0);
    TIM_ClearITPendingBit(TIM2, TIM_IT_Update);

    Laser_TimerRunning = 0;
    Laser_TimerMode = LASER_TIMER_MODE_IDLE;
    Laser_DelayElapsed = 0;
    Laser_PulseActive = 0;
    Laser_Off();
}

uint8_t Laser_TimerIsRunning(void)
{
    return Laser_TimerRunning;
}

uint8_t Laser_TimerIsFinished(void)
{
    return Laser_PulseFinished;
}

void TIM2_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);

        if (Laser_TimerMode == LASER_TIMER_MODE_DELAY)
        {
            Laser_DelayElapsed = 1;
            Laser_PulseActive = 1;
            Laser_TimerMode = LASER_TIMER_MODE_PULSE;
            Laser_On();

            TIM_Cmd(TIM2, DISABLE);
            TIM_SetAutoreload(TIM2, LASER_PULSE_TIMER_ARR);
            TIM_SetCounter(TIM2, 0);
            TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
            TIM_Cmd(TIM2, ENABLE);
        }
        else if (Laser_TimerMode == LASER_TIMER_MODE_PULSE)
        {
            Laser_Off();
            Laser_PulseActive = 0;
            Laser_PulseFinished = 1;
            Laser_TimerMode = LASER_TIMER_MODE_IDLE;
            Laser_TimerRunning = 0;
            TIM_Cmd(TIM2, DISABLE);
        }
        else
        {
            Laser_TimerStop();
        }
    }
}
