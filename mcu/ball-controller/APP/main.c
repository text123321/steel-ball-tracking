#include "Delay.h"
#include "oled.h"
#include "openmv.h"
#include "board.h"
#include "Emm_V5.h"
#include "laser.h"
#include "control.h"
#include "key.h"
#include "mpu6050.h"
#include "bluetooth.h"
#include <math.h>

#define MPU6050_GYRO_SCALE      16.4f
#define MPU6050_ACCEL_SCALE     16384.0f
#define MPU6050_RAD_TO_DEG      57.2957795f
#define MPU6050_CALIB_SAMPLES   500U
#define MPU6050_CALIB_DELAY_MS  2U
#define MPU6050_GYRO_DEADBAND   0.08f

volatile float roll = 0.0f;
volatile float pitch = 0.0f;
volatile float yaw = 0.0f;
volatile short ax = 0;
volatile short ay = 0;
volatile short az = 0;



float errorx;                                  
float errory;  
int VX=0,VY=0,VZ=0;
uint16_t AdjustFor_huancnt =0;
int start=0,start1=0,start2=0;

int ix,iy;

float Posx_KP=0.37  ,Posx_KI=0.01,Posx_KD=0.35/200;
float Posy_KP=0.18  ,Posy_KI=0.0,Posy_KD=0.0;
float debug_Integral_x = 0;
float debug_Last_errorx = 0;

extern int cx;
extern int cy;

#if 0
/* 未被调用；其中对 Motor_pinxyPos 的调用参数个数与定义不符，保留备查，不参与编译 */
void Car_pinPosyi2(float  x,float y, float tagetx,float tagety,int Car_ACC)
{ 	
 static float  Integral_x,Last_errorx, Integral_y,Last_errory, Integral_z,Last_errorz;

	errorx = x - tagetx;
	errory = y - tagety;

	if(errorx > -8 && errorx < 8) errorx = 0;
	if(errory > -8 && errory < 8) errory = 0;


		 Integral_x+=errorx;	                                 //累加X偏差
	debug_Integral_x = Integral_x;

	 if(Integral_x>100)Integral_x=100;
	 if(Integral_x<-100)Integral_x=-100;
	 VX=Posx_KP*errorx+Posx_KI*Integral_x+Posx_KD*(errorx-Last_errorx);       //位置式PID计算

	 Last_errorx=errorx;
	 debug_Last_errorx = Last_errorx;
	 Integral_y+=errory;	                                 //累加Y偏差
	 if(Integral_y>50)Integral_y=50;
	 if(Integral_y<-50)Integral_y=-50;
	 VY=Posy_KP*errory+Posy_KI*Integral_y+Posy_KD*(errory-Last_errory);       //位置式PID计算
	 Last_errory = errory;


		if(errorx>-8&&errorx<8&&errory>-8&&errory<8)
		{
			AdjustFor_huancnt++;
		}
		if(AdjustFor_huancnt>=8)
		{VX=0;VY=0;AdjustFor_huancnt=0;Integral_x=0;Integral_y=0;start2=1;delay_ms(1);}	//VY=0;

		if(VX>20)VX=20;
		if(VY>20)VY=20;
		if(VX<-20)VX=-20;
		if(VY<-20)VY=-20;
		Motor_pinxyPos(VX,VY,150); 
}
#endif


float motorx,motory;

float centerx;
float centery;
 int taget_x=256;
 int taget_y=276;




PID_t speed_y = {					//[原注释乱码，无法恢复]
	.Kp = 0.14,					//比例项权重0.09//0.06
	.Ki = 0.00008,					//积分项权重0.001//0.0018
	.Kd = 0.003,					//微分项权重0.01//0.9
	.ErrorInt_Max = 22000,				//积分限幅的最大值
	.ErrorInt_Min = -22000,				//积分限幅的最小值
	.OutMax = 15,				//输出限幅的最大值
	.OutMin = -15,				//输出限幅的最小值
};

PID_t speed_jbx = {					//内环PID结构体变量，定义的时候同时给部分成员赋初值
	.Kp = 0.25*0.6,					//比例项权重
	.Ki = 0,					//积分项权重
	.Kd = 0.2,					//微分项权重
	.ErrorInt_Max = 22000,				//积分限幅的最大值
	.ErrorInt_Min = -22000,				//积分限幅的最小值
	.OutMax = 25,				//输出限幅的最大值
	.OutMin = -25,				//输出限幅的最小值
};

int key_1,key_2,key_3;
int acccx=0;
int acccy=0;
void motor_speed(int motor1,int motor2)
{
		if(motor1>0){Emm_V5_Vel_Control(4,0,motor1,acccx,1);delay_ms(2);}else{Emm_V5_Vel_Control(4,1,-motor1,acccx,1);delay_ms(2);}
		if(motor2>0){Emm_V5_Vel_Control(3,1,motor2,acccy,1);delay_ms(2);}else{Emm_V5_Vel_Control(3,0,-motor2,acccy,1);delay_ms(2);}
		Emm_V5_Synchronous_motion(0);
		delay_ms(2);
}

int jiao_gy;

static void MPU6050_GetAccelAngle(short raw_ax, short raw_ay, short raw_az, float *acc_roll, float *acc_pitch)
{
    float acc_x = (float)raw_ax / MPU6050_ACCEL_SCALE;
    float acc_y = (float)raw_ay / MPU6050_ACCEL_SCALE;
    float acc_z = (float)raw_az / MPU6050_ACCEL_SCALE;

    *acc_roll = atan2f(acc_y, acc_z) * MPU6050_RAD_TO_DEG;
    *acc_pitch = -atan2f(acc_x, sqrtf(acc_y * acc_y + acc_z * acc_z)) * MPU6050_RAD_TO_DEG;
}

static float MPU6050_Deadband(float value)
{
    if((value > -MPU6050_GYRO_DEADBAND) && (value < MPU6050_GYRO_DEADBAND))
    {
        return 0.0f;
    }
    return value;
}

static uint8_t MPU6050_CalcAngles(uint16_t dt_ms)
{
    static uint8_t calibrated = 0;
    static float gyro_x_offset = 0.0f;
    static float gyro_y_offset = 0.0f;
    static float gyro_z_offset = 0.0f;
    static float acc_roll_offset = 0.0f;
    static float acc_pitch_offset = 0.0f;
    short raw_ax, raw_ay, raw_az, gx, gy, gz;
    float gyro_x, gyro_y, gyro_z;
    float acc_roll, acc_pitch;
    float dt;
    uint16_t i;

    if(!calibrated)
    {
        float sum_gx = 0.0f;
        float sum_gy = 0.0f;
        float sum_gz = 0.0f;
        float sum_acc_roll = 0.0f;
        float sum_acc_pitch = 0.0f;

        for(i = 0; i < MPU6050_CALIB_SAMPLES; i++)
        {
            if(MPU6050_Get_Data(&raw_ax, &raw_ay, &raw_az, &gx, &gy, &gz))
            {
                return 1;
            }

            MPU6050_GetAccelAngle(raw_ax, raw_ay, raw_az, &acc_roll, &acc_pitch);
            sum_gx += (float)gx;
            sum_gy += (float)gy;
            sum_gz += (float)gz;
            sum_acc_roll += acc_roll;
            sum_acc_pitch += acc_pitch;
            delay_ms(MPU6050_CALIB_DELAY_MS);
        }

        gyro_x_offset = sum_gx / (float)MPU6050_CALIB_SAMPLES;
        gyro_y_offset = sum_gy / (float)MPU6050_CALIB_SAMPLES;
        gyro_z_offset = sum_gz / (float)MPU6050_CALIB_SAMPLES;
        acc_roll_offset = sum_acc_roll / (float)MPU6050_CALIB_SAMPLES;
        acc_pitch_offset = sum_acc_pitch / (float)MPU6050_CALIB_SAMPLES;

        roll = 0.0f;
        pitch = 0.0f;
        yaw = 0.0f;
        calibrated = 1;
    }

    if(MPU6050_Get_Data(&raw_ax, &raw_ay, &raw_az, &gx, &gy, &gz))
    {
        return 1;
    }

    ax = raw_ax;
    ay = raw_ay;
    az = raw_az;

    dt = (float)dt_ms / 1000.0f;
    gyro_x = MPU6050_Deadband(((float)gx - gyro_x_offset) / MPU6050_GYRO_SCALE);
    gyro_y = MPU6050_Deadband(((float)gy - gyro_y_offset) / MPU6050_GYRO_SCALE);
    gyro_z = MPU6050_Deadband(((float)gz - gyro_z_offset) / MPU6050_GYRO_SCALE);

    MPU6050_GetAccelAngle(raw_ax, raw_ay, raw_az, &acc_roll, &acc_pitch);
    acc_roll -= acc_roll_offset;
    acc_pitch -= acc_pitch_offset;

    roll = 0.98f * (roll + gyro_x * dt) + 0.02f * acc_roll;
    pitch = 0.98f * (pitch + gyro_y * dt) + 0.02f * acc_pitch;
    yaw += gyro_z * dt;

    if(yaw > 180.0f) yaw -= 360.0f;
    else if(yaw < -180.0f) yaw += 360.0f;

    return 0;
}

PID_t speed_x = {	
	.Kp = 0.12,					
	.Ki = 0.002,					
	.Kd = 0.0015,				
	.ErrorInt_Max = 1500,				
	.ErrorInt_Min = -1500,			
	.OutMax = 50,			
	.OutMin = -50,			
};

extern int BX,BY;
static uint8_t Task1_LaserTriggerLocked = 0;
int Po_TargetX=340,Po_TargetY=275;

int X_Velz=30,X_Velf=30;
int X_Clkz=2,X_Clkf=2;


void Motor_pinxyPos(int x,int Car_ACC)
{
	if(x>0){ Emm_V5_Pos_Control(3,1,X_Velz,Car_ACC,x/X_Clkz,0,0);delay_ms(1); }
	if(x<0){ Emm_V5_Pos_Control(3,0,X_Velf,Car_ACC,-x/X_Clkf,0,0);delay_ms(1);}
}

//PID_t PO_XX = {					//内环PID结构体变量，定义的时候同时给部分成员赋初值
//	.Kp = -0.125,					//比例项权重/-0.125
//	.Ki = -0.0002,					//积分项权重/-0.0001
//	.Kd = -55.0,					//微分项权重/-18
//	.ErrorInt_Max = 22000,				//输出限幅的最大值
//	.ErrorInt_Min = -22000,				//输出限幅的最小值
//	.OutMax = 320,				//输出限幅的最大值
//	.OutMin = -320,				//输出限幅的最小值
//};


PID_t PO_XX3 = {					//内环PID结构体变量，定义的时候同时给部分成员赋初值
	.Kp = -0.355,					//比例项权重/-0.125
	.Ki = -0.00008,				//积分项权重/-0.0001
	.Kd = -5 ,  			//微分项权重/-18
	.ErrorInt_Max = 20000,				//输出限幅的最大值
	.ErrorInt_Min = -20000,				//输出限幅的最小值
	.OutMax = 320,				//输出限幅的最大值
	.OutMin = -320,				//输出限幅的最小值
//		.Target=360,		
};

PID_t PO_XX4 = {					//内环PID结构体变量，定义的时候同时给部分成员赋初值
	.Kp = -0.38,					//比例项权重/-0.125
	.Ki = -0.00008,				//积分项权重/-0.0001
	.Kd = -5 ,  			//微分项权重/-18
	.ErrorInt_Max = 20000,				//输出限幅的最大值
	.ErrorInt_Min = -20000,				//输出限幅的最小值
	.OutMax = 320,				//输出限幅的最大值
	.OutMin = -320,				//输出限幅的最小值
//		.Target=360,		
};



int jb_cw=0;
int flag_err=0;
extern volatile int time1;
 int main(void)
{
//    uint16_t rx_cx = 0;
//    uint8_t rx_cy = 0;
//    uint8_t rx_flag = 0;
    uint8_t mpu6050_ok = 0;

    delay_init();
    board_init();
    OpenMV_Init();
//    Bluetooth_Init();
//    delay_ms(20);
    OLED_Init();
//	Laser_Init();
//	Laser_TimerInit();
    OLED_Clear();
		Key_Init();
	TIM6_Init();
//	Emm_V5_Pos_Control( 2,  0,  100,  100,  1600,  1,  0);
	delay_ms(20);
	// 使能电机
//    Emm_V5_En_Control(0, true, false); //x轴电机
//    delay_ms(20);
//    Emm_V5_En_Control(3, true, false); //y轴电机
//    delay_ms(20);

    OLED_Clear();

//	Laser_On();
    mpu6050_ok = (MPU_Init() == 0);
	

	while(1)
    {
        if(mpu6050_ok)
        {
            if(MPU6050_CalcAngles(MPU6050_SAMPLE_MS))
            {
                mpu6050_ok = 0;
            }
        }
        delay_ms(MPU6050_SAMPLE_MS);
		

			
		 		key_1=Key1_IsPressed();
				key_2=Key2_IsPressed();
				
				
				
						PO_XX4.Actual=cx;
					PO_XX4.Target=360;			//356              //-5  248        5    465
							PID_Update(&PO_XX4);	
					
					if(PO_XX4.Out>0)
					{
						jb_cw=1;
					}
					else if(PO_XX4.Out<0)
					{
						jb_cw=0;
						
						PO_XX4.Out=-PO_XX4.Out;
					}
					Emm_V5_Pos_Control(1,jb_cw,100,0,(int)PO_XX4.Out,1,0);
					delay_ms(1);
				
					
					
					
				
//				if(key_1)
//				{
//					flag_err=1;
//					time1=0;
//				}
//				
//			
				
//				if(flag_err==0)
//				{
//						PO_XX3.Actual=cx;
//					PO_XX3.Target=360;			//356              //-5  248        5    465
//							PID_Update(&PO_XX3);	
//					
//					if(PO_XX3.Out>0)
//					{
//						jb_cw=1;
//					}
//					else if(PO_XX3.Out<0)
//					{
//						jb_cw=0;
//						
//						PO_XX3.Out=-PO_XX3.Out;
//					}
//					Emm_V5_Pos_Control(1,jb_cw,100,0,(int)PO_XX3.Out,1,0);
//					delay_ms(1);
//				}
//				

//				
//				else if(flag_err==1)
//				{
//				
//					if(time1<=125)
//					{
//							PO_XX3.Target=250;	
//					}
//					
//					else if(time1>=125&&time1<=300)
//					{
//								PO_XX3.Target=360;	
//					}
//									
//					else	if(time1>=300&&time1<=450)
//					{
//								PO_XX3.Target=465;	
//					}			
////						else	if(time1>=450&&time1<=500)
////					{
////								PO_XX3.Target=400;	
////					}
////					else	if(time1>=500)
////					{
////								PO_XX3.Target=460;	
////					}
//						PO_XX3.Actual=cx;
////					PO_XX.Target=360;			//356              //-5  248        5    465
//							PID_Update(&PO_XX3);	
//					
//					if(PO_XX3.Out>0)
//					{
//						jb_cw=1;
//					}
//					else if(PO_XX3.Out<0)
//					{
//						jb_cw=0;
//						
//						PO_XX3.Out=-PO_XX3.Out;
//					}
//					Emm_V5_Pos_Control(1,jb_cw,100,0,(int)PO_XX3.Out,1,0);
//					delay_ms(1);
//					

//					
//				}
					
		
				
//Emm_V5_Pos_Control(1,0,20,0,320,1,0);delay_ms(1);
		
	}
	
}		
			
