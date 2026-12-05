#include "DRV8870.h"

/*
 * TB6612FNG motor driver.
 *
 * Board wiring:
 *   PA6 -> AIN1       PA7 -> AIN2       PC6 -> PWMA / TIM8_CH1
 *   PB0 -> BIN1       PB1 -> BIN2       PC7 -> PWMB / TIM8_CH2
 *   STBY is tied to 3.3V on the board.
 *
 * The file name is kept as DRV8870.c to avoid changing the existing Keil
 * project and includes.
 */

#define TB6612_PWM_TIMER        TIM8
#define TB6612_PWM_PERIOD       4199U
#define TB6612_SPEED_MAX        1000

#define TB6612_AIN1_PORT        GPIOA
#define TB6612_AIN1_PIN         GPIO_Pin_6
#define TB6612_AIN2_PORT        GPIOA
#define TB6612_AIN2_PIN         GPIO_Pin_7

#define TB6612_BIN1_PORT        GPIOB
#define TB6612_BIN1_PIN         GPIO_Pin_0
#define TB6612_BIN2_PORT        GPIOB
#define TB6612_BIN2_PIN         GPIO_Pin_1

#define TB6612_PWMA_PORT        GPIOC
#define TB6612_PWMA_PIN         GPIO_Pin_6
#define TB6612_PWMA_SOURCE      GPIO_PinSource6

#define TB6612_PWMB_PORT        GPIOC
#define TB6612_PWMB_PIN         GPIO_Pin_7
#define TB6612_PWMB_SOURCE      GPIO_PinSource7

#define MOTOR_START_ENABLE      0
#define MOTOR_START_MIN         25
#define MOTOR_START_PWM         0

/*
 * The two motors are mounted in opposite physical directions on the chassis.
 * Keep the public API intuitive:
 *   Motor_Set(+speed, +speed) -> straight movement
 * and invert one side only at the hardware output layer.
 */
#define TB6612_INVERT_MOTOR_A   1
#define TB6612_INVERT_MOTOR_B   0

static int16_t spdA = 0;
static int16_t spdB = 0;

int moto_max = 800;

static int16_t Motor_Clamp(int16_t speed)
{
    if (speed > moto_max) {
        return (int16_t)moto_max;
    }
    if (speed < -moto_max) {
        return (int16_t)-moto_max;
    }
    return speed;
}

static int16_t Motor_ApplyStartCompensation(int16_t speed)
{
#if MOTOR_START_ENABLE
    if (speed > MOTOR_START_MIN && speed < MOTOR_START_PWM) {
        return MOTOR_START_PWM;
    }
    if (speed < -MOTOR_START_MIN && speed > -MOTOR_START_PWM) {
        return -MOTOR_START_PWM;
    }
#endif
    return speed;
}

static uint16_t Motor_SpeedToPwm(int16_t speed)
{
    int32_t abs_speed = speed;

    if (abs_speed < 0) {
        abs_speed = -abs_speed;
    }
    if (abs_speed > TB6612_SPEED_MAX) {
        abs_speed = TB6612_SPEED_MAX;
    }

    return (uint16_t)((abs_speed * TB6612_PWM_PERIOD) / TB6612_SPEED_MAX);
}

static void MotorA_SetDirection(int16_t speed)
{
    if (speed > 0) {
        GPIO_SetBits(TB6612_AIN1_PORT, TB6612_AIN1_PIN);
        GPIO_ResetBits(TB6612_AIN2_PORT, TB6612_AIN2_PIN);
    } else if (speed < 0) {
        GPIO_ResetBits(TB6612_AIN1_PORT, TB6612_AIN1_PIN);
        GPIO_SetBits(TB6612_AIN2_PORT, TB6612_AIN2_PIN);
    } else {
        GPIO_ResetBits(TB6612_AIN1_PORT, TB6612_AIN1_PIN);
        GPIO_ResetBits(TB6612_AIN2_PORT, TB6612_AIN2_PIN);
    }
}

static void MotorB_SetDirection(int16_t speed)
{
    if (speed > 0) {
        GPIO_SetBits(TB6612_BIN1_PORT, TB6612_BIN1_PIN);
        GPIO_ResetBits(TB6612_BIN2_PORT, TB6612_BIN2_PIN);
    } else if (speed < 0) {
        GPIO_ResetBits(TB6612_BIN1_PORT, TB6612_BIN1_PIN);
        GPIO_SetBits(TB6612_BIN2_PORT, TB6612_BIN2_PIN);
    } else {
        GPIO_ResetBits(TB6612_BIN1_PORT, TB6612_BIN1_PIN);
        GPIO_ResetBits(TB6612_BIN2_PORT, TB6612_BIN2_PIN);
    }
}

static void Refresh(void)
{
    int16_t hwA = spdA;
    int16_t hwB = spdB;

#if TB6612_INVERT_MOTOR_A
    hwA = -hwA;
#endif
#if TB6612_INVERT_MOTOR_B
    hwB = -hwB;
#endif

    MotorA_SetDirection(hwA);
    MotorB_SetDirection(hwB);

    TIM_SetCompare1(TB6612_PWM_TIMER, Motor_SpeedToPwm(hwA));
    TIM_SetCompare2(TB6612_PWM_TIMER, Motor_SpeedToPwm(hwB));
}

void Motor_Init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef tim;
    TIM_OCInitTypeDef oc;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA |
                           RCC_AHB1Periph_GPIOB |
                           RCC_AHB1Periph_GPIOC, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM8, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Mode = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;

    gpio.GPIO_Pin = TB6612_AIN1_PIN | TB6612_AIN2_PIN;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = TB6612_BIN1_PIN | TB6612_BIN2_PIN;
    GPIO_Init(GPIOB, &gpio);

    GPIO_ResetBits(TB6612_AIN1_PORT, TB6612_AIN1_PIN);
    GPIO_ResetBits(TB6612_AIN2_PORT, TB6612_AIN2_PIN);
    GPIO_ResetBits(TB6612_BIN1_PORT, TB6612_BIN1_PIN);
    GPIO_ResetBits(TB6612_BIN2_PORT, TB6612_BIN2_PIN);

    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
    gpio.GPIO_Pin = TB6612_PWMA_PIN | TB6612_PWMB_PIN;
    GPIO_Init(GPIOC, &gpio);

    GPIO_PinAFConfig(GPIOC, TB6612_PWMA_SOURCE, GPIO_AF_TIM8);
    GPIO_PinAFConfig(GPIOC, TB6612_PWMB_SOURCE, GPIO_AF_TIM8);

    TIM_TimeBaseStructInit(&tim);
    tim.TIM_Prescaler = 0;
    tim.TIM_CounterMode = TIM_CounterMode_Up;
    tim.TIM_Period = TB6612_PWM_PERIOD;
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TB6612_PWM_TIMER, &tim);

    TIM_OCStructInit(&oc);
    oc.TIM_OCMode = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_OCPolarity = TIM_OCPolarity_High;
    oc.TIM_Pulse = 0;

    TIM_OC1Init(TB6612_PWM_TIMER, &oc);
    TIM_OC2Init(TB6612_PWM_TIMER, &oc);

    TIM_OC1PreloadConfig(TB6612_PWM_TIMER, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TB6612_PWM_TIMER, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TB6612_PWM_TIMER, ENABLE);

    TIM_Cmd(TB6612_PWM_TIMER, ENABLE);
    TIM_CtrlPWMOutputs(TB6612_PWM_TIMER, ENABLE);

    Motor_Stop();
}

void Motor_Set(int16_t speedA, int16_t speedB)
{
    speedA = Motor_ApplyStartCompensation(speedA);
    speedB = Motor_ApplyStartCompensation(speedB);

    spdA = Motor_Clamp(speedA);
    spdB = Motor_Clamp(speedB);

    Refresh();
}

int16_t Motor_GetSpeedA(void)
{
    return spdA;
}

int16_t Motor_GetSpeedB(void)
{
    return spdB;
}

void Car_TurnLeft_Spin(uint16_t speed)
{
    Motor_Set(-(int16_t)speed, (int16_t)speed);
}

void Car_TurnRight_Spin(uint16_t speed)
{
    Motor_Set((int16_t)speed, -(int16_t)speed);
}

void Motor_Stop(void)
{
    spdA = 0;
    spdB = 0;
    Refresh();
}
