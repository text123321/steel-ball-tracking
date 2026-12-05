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


volatile uint32_t time;
extern float zaw_180,zaw;

void TIM6_Init(void)
{
    TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;
    NVIC_InitTypeDef         NVIC_InitStructure;

    /* 1. 使能TIM6时钟 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM6, ENABLE);

    /* 2. 设置定时器参数 */
    TIM_TimeBaseStructure.TIM_Period = 10000 - 1;           // 自动重装载值
    TIM_TimeBaseStructure.TIM_Prescaler = 84 - 1;           // 预分频值
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1; // 时钟分频系数
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up; // 向上计数模式
    TIM_TimeBaseInit(TIM6, &TIM_TimeBaseStructure);

    /* 3. 使能更新中断 */
    TIM_ITConfig(TIM6, TIM_IT_Update, ENABLE);

    /* 4. 配置NVIC中断优先级 */
    NVIC_InitStructure.NVIC_IRQChannel = TIM6_DAC_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;  // 抢占优先级
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0 ;         // 子优先级
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    /* 5. 使能定时器 */
    TIM_Cmd(TIM6, ENABLE);
}
int MAX_INTEGRAL=600;
int MAX_TURN=300;
int16_t Track_Control(float Track_p, float Track_i, float Track_d)
{
    float p, i, d, Track;
     static float	error,integral,last_error;
    error = -gray_status[0];
    
    // PID计算
    p = Track_p * error;
    
    integral += error;
    if(integral > MAX_INTEGRAL) integral = MAX_INTEGRAL;
    if(integral < -MAX_INTEGRAL) integral = -MAX_INTEGRAL;
    i = Track_i * integral;
    
    d = Track_d * (error - last_error);
    
    Track = p + i + d;
    

    if(Track > MAX_TURN) Track = MAX_TURN;
    if(Track < -MAX_TURN) Track = -MAX_TURN;
   
    last_error = error;
//		 if(error==0)
//		 {
//			 p=0;i=0;d=0;
//			 integral=0;
//		 }
		return  Track;
}

float Angle_Turn (float Angle_KP,float Angle_KI,float Angle_KD, float tagetz,float z)
{ 	
	 static float errorz,Integral_z,Last_errorz,VZ;
	 errorz=tagetz-z;	
	float zaw_use;
	zaw_use=zaw;
                        
	 if(errorz>180)
	{
		zaw_use+=360;
	}
	else if(errorz<-180)
	{
		zaw_use-=360; 
	}
		else
		{
		
			zaw_use=zaw;
		}
	errorz=tagetz-zaw_use; 
	Integral_z+=errorz;
	if(Integral_z>400)Integral_z=400;
	if(Integral_z<-400)Integral_z=-400;
	VZ=Angle_KP*errorz+Angle_KI*Integral_z+Angle_KD*(errorz-Last_errorz);     
		Last_errorz=errorz;
		
		return VZ;
}

 int time_flag1=0,vvv1,zhilinflag;
 int time_flag2=0,vvv2,zhilinflag2;
int time_flag3=0,vvv3;
int time1;
int time2;
int time3;
void TIM6_DAC_IRQHandler(void)																//10ms
{
    if (TIM_GetITStatus(TIM6, TIM_IT_Update) != RESET)
    {
			 zaw_180=sReg[Roll+2]/ 32768.0f * 180.0f;
//			 zaw_180=zaw_180-90;
			 zaw=zaw_180+360.0f-360.f*(int)((zaw_180+360.0f)/360.0f);
				time++;
			
			
			
				if(time_flag1==1)
				{
							time1++;
						if(time1>=9)
						{
							time1=0;
							vvv1++;
						}
				}
				
				
			
				if(time_flag2==1)
				{
							time2++;
						if(time2>=3)
						{
							time2=0;
							vvv2++;
						}
				}
						
				if(time_flag3==1)
				{
							time3++;
						if(time3>=4)
						{
							time3=0;
							vvv3++;
						}
				}
				
				
				
			
        TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
    }
}
