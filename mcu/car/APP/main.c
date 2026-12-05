#include "Delay.h"
#include "HWT101.h"
#include "UART2.h"
#include "DRV8870.h"
#include "soft_i2c.h"
#include "gray_detection.h"
#include "nchd12.h"
#include "control.h"
#include "oled.h"
#include "usart1.h"
#include "fifo.h"
#include "board.h"
#include "key.h"
#include "menu.h"
#include "task.h" 
#include "Encoder.h"
#include "bluetooth.h"

float zaw;     // 偏航角
float zaw_180;
uint32_t ee;
int key1,key2,key3,key4,task=0;
extern int task1_n,task1_flag,task1_n_flag,task1_que,turn,time_flag;
extern volatile uint32_t time;
 int16_t xunji;
 
 
int mode=1000;
extern int16_t MOTO1,MOTO2;
extern int16_t moto;
int brak_flag;
int timer_daley=0;
int flag=0;
extern int time_flag1,vvv1;
extern int time_flag2,vvv2;
extern int zhilinflag2;
extern int zhilinflag;
extern int mode;
int zzz1,zzz2;
int accc=0;
/* 右下角任务计时器：未运行任务时显示 0.0，选择任务后从当前时刻重新计时。 */
static void OLED_ShowTaskRunSeconds(uint8_t is_running, uint32_t task_start_time, uint32_t task_now_time)
{
    static uint32_t last_tenths = 0xFFFFFFFFU;
    uint32_t tenths;
    uint32_t seconds;
    uint32_t decimal;
    char text[6];
    uint8_t i;

    if(is_running == 0U)
    {
        tenths = 0U;
    }
    else
    {
        tenths = (uint32_t)(task_now_time - task_start_time) / 10U;
    }

    if(tenths == last_tenths)
    {
        return;
    }
    last_tenths = tenths;

    if(tenths > 9999U)
    {
        tenths = 9999U;
    }

    seconds = tenths / 10U;
    decimal = tenths % 10U;

    text[0] = (seconds >= 100U) ? (char)('0' + seconds / 100U) : ' ';
    text[1] = (seconds >= 10U)  ? (char)('0' + (seconds / 10U) % 10U) : ' ';
    text[2] = (char)('0' + seconds % 10U);
    text[3] = '.';
    text[4] = (char)('0' + decimal);
    text[5] = '\0';

    for(i = 0; i < 5U; i++)
    {
        OLED_ShowChar(4, (uint8_t)(12U + i), text[i]);
    }
}
int main(void)
{
	int last_task = -1;
    uint32_t task_timer_start_time = 0;
    uint32_t task_timer_now_time = 0;
	
	delay_init();
	Motor_Init();
	TIM6_Init();				//10ms
	HWT101_Init();
	Bluetooth_Init();
	i2c_CheckDevice(0x41);
	Encoder_Init();
	OLED_Init();
	OLED_Clear();
	Key_Init();

while(1)
	{
			OLED_Show_Task();
	
			gray_state.state=pca9555_read_bit12(0x20<<1);    // 读取 12 路灰度传感器
			gpio_input_check_channel_12_linewidth_10mm();    // 更新 10mm 黑线偏差
			gpio_input_check_channel_12_linewidth_20mm();    // 更新 20mm 黑线偏差
			if(last_task != task)
			{
				Task_ResetAll();
                if(task != 0)
                {
                    task_timer_start_time = time;
                }
				last_task = task;
			}

            task_timer_now_time = time;
            if((task == 1) && (Task1_IsTimerStopped() != 0U))
            {
                task_timer_now_time = Task1_GetStopTime();
            }
            OLED_ShowTaskRunSeconds((task != 0) ? 1U : 0U, task_timer_start_time, task_timer_now_time);

            switch(task)
            {
                case 1:
                    task1();
                    break;

                case 2:
                    task2();
                    break;

                case 3:
                    task3();
                    break;

                case 4:
                    task4();
                    break;

                case 5:
                    task5();
                    break;

                default:
                    Motor_Stop();
                    break;
            }
		

		
		
	
//			}

			
	}
}











