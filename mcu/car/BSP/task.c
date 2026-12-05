#include "task.h"
#include "control.h"
#include "Delay.h"
#include "HWT101.h"
#include "UART2.h"
#include "DRV8870.h"
#include "soft_i2c.h"
#include "gray_detection.h"
#include "nchd12.h"
#include "oled.h"
#include "usart1.h"
#include "fifo.h"
#include "board.h"
#include "key.h"
#include "menu.h"
#include "Encoder.h"


#define  run_tine  100
#define  moto_v  350
extern int key1,key2,key3,key4;
extern volatile uint32_t time;
extern int task;
extern int16_t xunji;
int16_t MOTO1,MOTO2;
int16_t moto;
int task1_n=0,task1_flag=1,task1_n_flag=0,task1_que=1;
int turn;
extern int time_flag;
extern int time_flag1,vvv1;
extern int time_flag2,vvv2;
extern int time_flag3,vvv3;
extern int zhilinflag;
extern int zhilinflag2;
extern int mode;

#define STOP_LINE_MIN_BLACK_COUNT      4U
#define STOP_LINE_LEAVE_CONFIRM_COUNT  5U
#define STOP_LINE_HIT_CONFIRM_COUNT    3U
#define STOP_LINE_MIN_RUN_TICKS        200U
#define STOP_LINE_BRAKE_SPEED          280
#define STOP_LINE_BRAKE_MIN_TICKS      8U
#define STOP_LINE_BRAKE_MAX_TICKS      5U
#define STOP_LINE_ENCODER_STOP_DELTA   2
#define GRAY_12CH_MASK                 0x0FFFU

static uint8_t stop_line_armed = 0;
static uint8_t stop_line_leave_count = 0;
static uint8_t stop_line_hit_count = 0;
static uint8_t stop_line_stopped = 0;
static uint32_t stop_line_arm_time = 0;

static uint8_t stop_line_brake_started = 0;
static uint8_t stop_line_brake_done = 0;
static uint32_t stop_line_brake_start_time = 0;
static uint32_t stop_line_last_sample_time = 0;

static uint8_t task1_started = 0;
static uint8_t task1_done = 0;
static uint32_t task1_start_time = 0;
static uint32_t task1_stop_time = 0;
static uint8_t task1_stop_time_latched = 0;

#define TASK2_LAUNCH_TICKS       100U
#define TASK2_ACCEL_TICKS        270U
#define TASK2_DECEL_START_TICKS  380U
#define TASK2_DECEL_TICKS        460U
#define TASK2_TOTAL_TICKS        1000U
#define TASK2_START_SPEED        140
#define TASK2_RUN_SPEED          340

static uint8_t task2_started = 0;
static uint8_t task2_done = 0;
static uint32_t task2_start_time = 0;

#define TASK3_LAUNCH_TICKS       10U
#define TASK3_ACCEL_TICKS        350U
#define TASK3_DECEL_START_TICKS  2400U
#define TASK3_TOTAL_TICKS        2900U
#define TASK3_START_SPEED        120
#define TASK3_RUN_SPEED          255

static uint8_t task3_started = 0;
static uint8_t task3_done = 0;
static uint32_t task3_start_time = 0;

static int16_t Abs16(int16_t value)
{
    return (value < 0) ? (int16_t)-value : value;
}

/* 从连续相邻的灰度传感器黑线数量判断是否压到宽停止线。*/
static uint8_t Gray_HasAdjacentBlack(uint16_t state, uint8_t min_count)
{
    uint8_t i;
    uint8_t black_count = 0;
    uint16_t state_12ch = state & GRAY_12CH_MASK;

    for(i = 0; i < 12; i++)
    {
        if((state_12ch & (1U << i)) != 0U)
        {
            black_count++;
            if(black_count >= min_count)
            {
                return 1U;
            }
        }
        else
        {
            black_count = 0;
        }
    }

    return 0U;
}

/* 离开 A 点后才使能停止线检测，再次回到 A 点时触发停车。*/
static uint8_t StopLine_ShouldStop(uint16_t state)
{
    uint8_t on_stop_line;

    if(stop_line_stopped != 0U)
    {
        return 1U;
    }

    on_stop_line = Gray_HasAdjacentBlack(state, STOP_LINE_MIN_BLACK_COUNT);

    if(stop_line_armed == 0U)
    {
        if(on_stop_line == 0U)
        {
            if(stop_line_leave_count < STOP_LINE_LEAVE_CONFIRM_COUNT)
            {
                stop_line_leave_count++;
            }
            if(stop_line_leave_count >= STOP_LINE_LEAVE_CONFIRM_COUNT)
            {
                stop_line_armed = 1U;
                stop_line_arm_time = time;
            }
        }
        else
        {
            stop_line_leave_count = 0;
        }

        return 0U;
    }

    if(on_stop_line != 0U)
    {
        if((uint32_t)(time - stop_line_arm_time) < STOP_LINE_MIN_RUN_TICKS)
        {
            stop_line_hit_count = 0;
            return 0U;
        }

        if(stop_line_hit_count < STOP_LINE_HIT_CONFIRM_COUNT)
        {
            stop_line_hit_count++;
        }
        if(stop_line_hit_count >= STOP_LINE_HIT_CONFIRM_COUNT)
        {
            stop_line_stopped = 1U;
            return 1U;
        }
    }
    else
    {
        stop_line_hit_count = 0;
    }

    return 0U;
}

/* 复位 A 点停止线检测状态，方便从菜单重新运行任务一。*/
static void StopLine_Reset(void)
{
    stop_line_armed = 0;
    stop_line_leave_count = 0;
    stop_line_hit_count = 0;
    stop_line_stopped = 0;
    stop_line_arm_time = 0;
    stop_line_brake_started = 0;
    stop_line_brake_done = 0;
    stop_line_brake_start_time = 0;
    stop_line_last_sample_time = 0;
}

/* 短时间反向给 PWM 急停，编码器变化足够小时切到完全停车。*/
static uint8_t StopLine_EmergencyBrake(void)
{
    int16_t encoder3_delta;
    int16_t encoder4_delta;

    if(stop_line_brake_done != 0U)
    {
        Motor_Stop();
        return 1U;
    }

    if(stop_line_brake_started == 0U)
    {
        stop_line_brake_started = 1U;
        stop_line_brake_start_time = time;
        stop_line_last_sample_time = time;
        Read_Speed(3);
        Read_Speed(4);
        Motor_Set(-STOP_LINE_BRAKE_SPEED, -STOP_LINE_BRAKE_SPEED);
        return 0U;
    }

    if(time == stop_line_last_sample_time)
    {
        Motor_Set(-STOP_LINE_BRAKE_SPEED, -STOP_LINE_BRAKE_SPEED);
        return 0U;
    }

    stop_line_last_sample_time = time;
    encoder3_delta = Read_Speed(3);
    encoder4_delta = Read_Speed(4);

    if((uint32_t)(time - stop_line_brake_start_time) < STOP_LINE_BRAKE_MIN_TICKS)
    {
        Motor_Set(-STOP_LINE_BRAKE_SPEED, -STOP_LINE_BRAKE_SPEED);
        return 0U;
    }

    if(((Abs16(encoder3_delta) + Abs16(encoder4_delta)) > STOP_LINE_ENCODER_STOP_DELTA) &&
       ((uint32_t)(time - stop_line_brake_start_time) < STOP_LINE_BRAKE_MAX_TICKS))
    {
        Motor_Set(-STOP_LINE_BRAKE_SPEED, -STOP_LINE_BRAKE_SPEED);
        return 0U;
    }

    stop_line_brake_done = 1U;
    Motor_Stop();
    return 1U;
}

/* 在 OLED 第 3 行显示任务用时，格式为 Time:ss.s。*/
static void Task_ShowElapsedTime(uint32_t start_time, uint32_t now_time)
{
    uint32_t tenths = (now_time - start_time) / 10U;
    uint32_t seconds = tenths / 10U;
    uint32_t decimal = tenths % 10U;

    if(seconds > 99U)
    {
        seconds = 99U;
    }

    OLED_ShowString(3, 1, "Time:");
    OLED_ShowNum(3, 6, seconds, 2);
    OLED_ShowChar(3, 8, '.');
    OLED_ShowNum(3, 9, decimal, 1);
    OLED_ShowChar(3, 10, 's');
}

/* 菜单切换任务时调用，清除任务一状态。*/
void Task_ResetAll(void)
{
    StopLine_Reset();
    task1_started = 0;
    task1_done = 0;
    task1_start_time = 0;
    task1_stop_time = 0;
    task1_stop_time_latched = 0;
    task2_started = 0;
    task2_done = 0;
    task2_start_time = 0;
    task3_started = 0;
    task3_done = 0;
    task3_start_time = 0;
    Motor_Stop();
}

uint8_t Task1_IsTimerStopped(void)
{
    return task1_stop_time_latched;
}

uint32_t Task1_GetStopTime(void)
{
    return task1_stop_time;
}

void Control(void)
{

}
void Control2(void)
{


}


void task0(void)
{


}
void task1(void)
{
			if(task1_started == 0U)
			{
				task1_started = 1U;
				task1_start_time = time;
			}

			if(task1_done != 0U)
			{
				StopLine_EmergencyBrake();
				Task_ShowElapsedTime(task1_start_time, task1_stop_time);
				return;
			}

			xunji=Track_Control(250,0,2);				//motor=310，xunji=Track_Control(120,0,0);	
			moto=324;																											//20s,motor=320					//30s,motor=220	
			turn=0;
			MOTO1=moto-xunji-turn;
			MOTO2=moto+xunji+turn;

				 if(StopLine_ShouldStop(gray_state.state) != 0U)
				 {
					if(task1_stop_time_latched == 0U)
					{
						task1_stop_time = time;
						task1_stop_time_latched = 1U;
						task1_done = 1U;
					}
					MOTO1 = 0;
					MOTO2 = 0;
					StopLine_EmergencyBrake();
					Task_ShowElapsedTime(task1_start_time, task1_stop_time);
				 }
				 else
				 {
					Motor_Set(MOTO1, MOTO2);
				 }
}

int flag11;
int flag22;
int flag33;
int ting_flag;
int lll;
//void task2(void)
//{
//			xunji=Track_Control(40,0,0);				
//			moto=210;																														
//			turn=0;
//			MOTO1=moto-xunji-turn;
//			MOTO2=moto+xunji+turn;
//			Motor_Set(MOTO1,MOTO2);
	
//					if(flag11==0)
//					{
//							time_flag1=1;
//						flag11=1;
//					}
//	
//						if(time_flag1==1)
//					{
//						
//						moto=160+vvv1;
//						if(vvv1>=50)
//						{
//							time_flag1=1;
//							vvv1=50;
//						}
//							xunji=Track_Control(40,0,0);	
//					MOTO1=moto-xunji-turn;
//					MOTO2=moto+xunji+turn;
//					
//					Motor_Set(MOTO1,MOTO2);
//						if(vvv1>=50)
//						{
//							time_flag1=0;
//							vvv1=0;
//						}
//					}
//					
//					if(time_flag1==0)
//					{
//						
//						xunji=Track_Control(45,0,0);	
//					moto=243;
//					MOTO1=moto-xunji-turn;
//					MOTO2=moto+xunji+turn;
//					
//					Motor_Set(MOTO1,MOTO2);
//						lll=1;
//						
//					}
//					
//					
//					

//					if(lll==1)							
//					{
//						time_flag3=1;
//						flag33=1;
//						vvv3=0;
//						time_flag1=2;
//					}
//					
//					if(time_flag3==1)
//					{
//							moto=230-vvv3;

//                        xunji=Track_Control(40,0,0);	
//                        MOTO1=moto-xunji-turn;
//                        MOTO2=moto+xunji+turn;
//						Motor_Set(MOTO1,MOTO2);
//                    	if(vvv3>=100)
//						{
//							time_flag3=0;
//							vvv3=0;
//							
//						}
//					
//					}
//					
//					if(time_flag3==0&&flag33==1&&ting_flag==0)
//					{
//						Motor_Set(0,0);
//					}
					
					
					
					
					
					
					
					
//					if((flag22==0) && (Gray_HasAdjacentBlack(gray_state.state, 4U) != 0U))
//					{
//						time_flag2=1;
//						flag22=1;
//						vvv2=0;
//						ting_flag=1;
//					}

//					if(flag22==1)
//					{
//					if(time_flag2==1)
//					{
//						moto=150-vvv2;

//                        xunji=Track_Control(40,0,0);	
//                        MOTO1=moto-xunji-turn;
//                        MOTO2=moto+xunji+turn;
//						Motor_Set(MOTO1,MOTO2);
//                    	if(vvv2>=50)
//						{
//							time_flag2=0;
//							vvv2=0;
//							
//						}
//					}
//						
//					if(time_flag2==0)
//					{
//			
//					moto=0;

//					
//					Motor_Set(0,0);
//						
//					}
//					return;
//					}
	
	
	
//}
	
	

void task2(void)
{
			const int16_t max_turn = 120;
			uint32_t elapsed;
			int16_t speed;

			if(task2_started == 0U)
			{
				task2_started = 1U;
				task2_done = 0U;
				task2_start_time = time;
			}

			if(task2_done != 0U)
			{
				Motor_Set(0,0);
				return;
			}

			elapsed = (uint32_t)(time - task2_start_time);
			if(elapsed >= TASK2_TOTAL_TICKS)
			{
				task2_done = 1U;
				Motor_Set(0,0);
				return;
			}

			if(elapsed >= TASK2_DECEL_START_TICKS)
			{
				if(elapsed >= (TASK2_DECEL_START_TICKS + TASK2_DECEL_TICKS))
				{
					Motor_Set(0,0);
					return;
				}

				speed = (int16_t)(((uint32_t)TASK2_RUN_SPEED *
				                   (TASK2_DECEL_START_TICKS + TASK2_DECEL_TICKS - elapsed)) /
				                  TASK2_DECEL_TICKS);
			}
			else if(elapsed < TASK2_LAUNCH_TICKS)
			{
				speed = (int16_t)(((uint32_t)TASK2_START_SPEED * elapsed) /
				                  TASK2_LAUNCH_TICKS);
			}
			else if(elapsed < TASK2_ACCEL_TICKS)
			{
				speed = (int16_t)(TASK2_START_SPEED +
				                  (((uint32_t)(TASK2_RUN_SPEED - TASK2_START_SPEED) *
				                    (elapsed - TASK2_LAUNCH_TICKS)) /
				                   (TASK2_ACCEL_TICKS - TASK2_LAUNCH_TICKS)));
			}
			else
			{
				speed = TASK2_RUN_SPEED;
			}

			moto = speed;
			turn = Track_Control(80,0,0);
			if(turn > max_turn)
			{
				turn = max_turn;
			}
			if(turn < -max_turn)
			{
				turn = -max_turn;
			}
			if(turn > speed)
			{
				turn = speed;
			}
			if(turn < -speed)
			{
				turn = -speed;
			}

			MOTO1 = moto - turn;
			MOTO2 = moto + turn;
			Motor_Set(MOTO1,MOTO2);


}

int flag11;
int flag22;
int flag33;
int ting_flag;
void task3(void)
{
					
					
					
						
					if(flag11==0)
					{
							time_flag1=1;
						flag11=1;
					}
	
						if(time_flag1==1)
					{
						
						moto=160+vvv1;
						if(vvv1>=70)
						{
							time_flag1=1;
							vvv1=70;
						}
							xunji=Track_Control(40,0,0);	
					MOTO1=moto-xunji-turn;
					MOTO2=moto+xunji+turn;
					
					Motor_Set(MOTO1,MOTO2);
						if(vvv1>=70)
						{
							time_flag1=0;
							vvv1=0;
						}
					}
					
					if(time_flag1==0)
					{
						
						xunji=Track_Control(45,0,0);	
					moto=243;
					MOTO1=moto-xunji-turn;
					MOTO2=moto+xunji+turn;
					
					Motor_Set(MOTO1,MOTO2);
					}
					
					
					
					
					if(zaw<=100&&zaw>=80&&flag33==0)
					{
						time_flag3=1;
						flag33=1;
						vvv3=0;
						time_flag1=2;
					}
					
					if(time_flag3==1)
					{
							moto=240-vvv3;

                        xunji=Track_Control(40,0,0);	
                        MOTO1=moto-xunji-turn;
                        MOTO2=moto+xunji+turn;
						Motor_Set(MOTO1,MOTO2);
                    	if(vvv3>=90)
						{
							time_flag3=0;
							vvv3=0;
							
						}
					
					}
					
					if(time_flag3==0&&flag33==1&&ting_flag==0)
					{
						moto=155;

                        xunji=Track_Control(40,0,0);	
                        MOTO1=moto-xunji-turn;
                        MOTO2=moto+xunji+turn;
						Motor_Set(MOTO1,MOTO2);
					}
					
					
					
					
					
					
					
					
					if((flag22==0) && (Gray_HasAdjacentBlack(gray_state.state, 4U) != 0U))
					{
						time_flag2=1;
						flag22=1;
						vvv2=0;
						ting_flag=1;
					}

					if(flag22==1)
					{
					if(time_flag2==1)
					{
						moto=150-vvv2;

                        xunji=Track_Control(40,0,0);	
                        MOTO1=moto-xunji-turn;
                        MOTO2=moto+xunji+turn;
						Motor_Set(MOTO1,MOTO2);
                    	if(vvv2>=50)
						{
							time_flag2=0;
							vvv2=0;
							
						}
					}
						
					if(time_flag2==0)
					{
			
					moto=0;

					
					Motor_Set(0,0);
						
					}
					return;
					}
//					if(flag22==1 && time_flag2==0)
//					{
//						Motor_Set(0,0);
//						return;
//					}
		
	
	
//    uint32_t elapsed;

//    if(task3_started == 0U)
//    {
//        task3_started = 1U;
//        task3_done = 0U;
//        task3_start_time = time;
//    }

//    if(task3_done != 0U)
//    {
//        Motor_Set(0,0);
//        return;
//    }

//    elapsed = (uint32_t)(time - task3_start_time);
//    if(elapsed >= TASK3_TOTAL_TICKS)
//    {
//        task3_done = 1U;
//        Motor_Set(0,0);
//        return;
//    }

//    if(elapsed >= TASK3_DECEL_START_TICKS)
//    {
//        moto = (int16_t)(((uint32_t)TASK3_RUN_SPEED * (TASK3_TOTAL_TICKS - elapsed)) /
//                         (TASK3_TOTAL_TICKS - TASK3_DECEL_START_TICKS));
//    }
//    else if(elapsed < TASK3_LAUNCH_TICKS)
//    {
//        moto = (int16_t)(((uint32_t)TASK3_START_SPEED * elapsed) /
//                         TASK3_LAUNCH_TICKS);
//    }
//    else if(elapsed < TASK3_ACCEL_TICKS)
//    {
//        moto = (int16_t)(TASK3_START_SPEED +
//                         (((uint32_t)(TASK3_RUN_SPEED - TASK3_START_SPEED) *
//                           (elapsed - TASK3_LAUNCH_TICKS)) /
//                          (TASK3_ACCEL_TICKS - TASK3_LAUNCH_TICKS)));
//    }
//    else
//    {
//        moto = TASK3_RUN_SPEED;
//    }

//    turn = 0;
////    xunji = Track_Control(40,0,0);
//	xunji = Track_Control(35,0,6);


//	
//    if(elapsed < TASK3_ACCEL_TICKS)
//    {
//        if(xunji > moto)
//        {
//            xunji = moto;
//        }
//        if(xunji < -moto)
//        {
//            xunji = -moto;
//        }
//    }
//    MOTO1 = moto - xunji - turn;
//    MOTO2 = moto + xunji + turn;
//    Motor_Set(MOTO1,MOTO2);
}

void task4(void)
{
OLED_ShowString(2, 1, "Task4 Running");
}
void task5(void)
{
OLED_ShowString(2, 1, "Task5 Running");
}



