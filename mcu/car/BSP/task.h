#ifndef __TASK_H
#define __TASK_H 

#include "sys.h" 

void Control(void);
void Control2(void);

void Task_ResetAll(void);
uint8_t Task1_IsTimerStopped(void);
uint32_t Task1_GetStopTime(void);
void task0(void);
void task1(void);
void task2(void);

void task3(void);
void task4(void);
void task5(void);


#endif

