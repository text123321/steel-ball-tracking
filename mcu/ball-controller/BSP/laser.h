#ifndef __LASER_H
#define __LASER_H

#include <stm32f4xx.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LASER_TIMER_PSC        (8400U - 1U)
#define LASER_DELAY_TIMER_ARR  (30000U - 1U)
#define LASER_PULSE_TIMER_ARR  (10000U - 1U)

void Laser_Init(void);
void Laser_On(void);
void Laser_Off(void);
void Laser_Toggle(void);
uint8_t Laser_GetState(void);

void Laser_TimerInit(void);
void Laser_TimerStart(void);
void Laser_TimerStop(void);
uint8_t Laser_TimerIsRunning(void);
uint8_t Laser_TimerIsFinished(void);

#ifdef __cplusplus
}
#endif

#endif /* __LASER_H */
