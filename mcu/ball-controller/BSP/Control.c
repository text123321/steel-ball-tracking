#include "control.h"
#include "stm32f4xx.h"                  // Device header
#include "soft_i2c.h"
#include "gray_detection.h"
#include "nchd12.h"
#include "delay.h"




int16_t Track_Control(float Track_p, float Track_i, float Track_d)
{
    float p, i, d, Track;
     static float	error,integral,last_error;
    error = -gray_status[0];
    
    // PID计算
    p = Track_p * error;
    
    integral += error;
//    if(integral > MAX_INTEGRAL) integral = MAX_INTEGRAL;
//    if(integral < -MAX_INTEGRAL) integral = -MAX_INTEGRAL;
    i = Track_i * integral;
    
    d = Track_d * (error - last_error);
    
    Track = p + i + d;
    

//    if(turn > MAX_TURN) turn = MAX_TURN;
//    if(turn < -MAX_TURN) turn = -MAX_TURN;
   
    last_error = error;
		 
		return  Track;
}

void PID_Update(PID_t *p)
{
	//上一次误差赋值
	p->Error1 = p->Error0;					
	//偏差计算
	p->Error0 = p->Target - p->Actual;		
	//积分
	p->ErrorInt += p->Error0;	
	//积分限幅
	if (p->ErrorInt > p-> ErrorInt_Max) {p->ErrorInt = p->ErrorInt_Max;}	
	if (p->ErrorInt < p->ErrorInt_Min) {p->ErrorInt = p->ErrorInt_Min;}	
	//输出计算
	p->Out = p->Kp * p->Error0 + p->Ki * p->ErrorInt + p->Kd * (p->Error0 - p->Error1);
	//输出限幅
	if (p->Out > p->OutMax) {p->Out = p->OutMax;}	
	if (p->Out < p->OutMin) {p->Out = p->OutMin;}	
}
void PID_ErrorInt_Clear(PID_t *p)
{
	p->ErrorInt = 0;
}

//jb0_max=250;
//jb1_max=300;

//void PID_Update(PID_t *p)
//{
//	//上一次误差赋值
//	p->Error1 = p->Error0;					
//	//偏差计算
//	p->Error0 = p->Target - p->Actual;		
//	//积分
//	
//	if(p->Error0>0)
//	{
//		p->dir=1;
//		p->OutMax=300;
//	}
//		else if(p->Error0<0)
//	{
//		p->dir=0;
//		p->OutMax=250;
//		
//	}
//	
//	p->ErrorInt += p->Error0;	
//	//积分限幅
//	if (p->ErrorInt > p-> ErrorInt_Max) {p->ErrorInt = p->ErrorInt_Max;}	
//	if (p->ErrorInt < p->ErrorInt_Min) {p->ErrorInt = p->ErrorInt_Min;}	
//	//输出计算
//	p->Out = p->Kp * p->Error0 + p->Ki * p->ErrorInt + p->Kd * (p->Error0 - p->Error1);
//	//输出限幅
//	if (p->Out > p->OutMax) {p->Out = p->OutMax;}	
//	if (p->Out < p->OutMin) {p->Out = p->OutMin;}	
//}
//void PID_ErrorInt_Clear(PID_t *p)
//{
//	p->ErrorInt = 0;
//}


void TIM6_Init(void)
{
    TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;
    NVIC_InitTypeDef         NVIC_InitStructure;

    /* 1. 使能TIM6时钟 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM6, ENABLE);

    /* 2. 配置定时器基本参数 */
    TIM_TimeBaseStructure.TIM_Period = 10000 - 1;           // 自动重装载值
    TIM_TimeBaseStructure.TIM_Prescaler = 84 - 1;           // 预分频值
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1; // 时钟分频因子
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

 int time_flag1,vvv1,zhilinflag;
 int time_flag2,vvv2,zhilinflag2;
volatile int time1;
int time2;
void TIM6_DAC_IRQHandler(void)																//10ms
{
    if (TIM_GetITStatus(TIM6, TIM_IT_Update) != RESET)
    {
					
//				if(time_flag1==0)
//				{
						time1++;
//						if(time1>=1)
//						{
//							time1=0;
//							vvv1++;
//						}
//				}
				
				
			
//				if(time_flag2==0)
//				{
//						time2++;
//						if(time2>=2)
//						{
//							time2=0;
//							vvv2++;
//						}
				}
				
				
				
				
        TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
    
}