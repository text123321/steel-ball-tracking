#ifndef _SYS_H
#define _SYS_H

#include "stm32f4xx.h"                  // Device header
#include "Delay.h"
/*MPU9250*/
//#include "mpu9250.h"
//#include "mpuiic.h"
//#include "dmpKey.h"
//#include "dmpmap.h"
//#include "inv_mpu.h"
//#include "inv_mpu_dmp_motion_driver.h"


#include <stdio.h>
#include <stm32f4xx_rcc.h>
#include <stm32f4xx_i2c.h>
#include <stm32f4xx_gpio.h>

//#include "mpuiic.h"
//#include "mpu6050.h"
//#include "inv_mpu.h"
//#include "inv_mpu_dmp_motion_driver.h"
//#include "dmpKey.h"
//#include "dmpmap.h"
//#include "exit.h"
//#include "wit_c_sdk.h"
//#include "UART2.h"
//#include "Timer.h"
//#include "HWT101.h"
//#include "control.h"
//#include "view.h"
//#include "Key.h"
//#include "OLED.h"
//#include "key.h"
//#include "menu.h"
//#include "encoder.h"
//#include "motor.h"
//#include "pwm.h"
//#include "Sensor.h"




extern int a_text,b_text;
extern float Pitch1,Roll1,Yaw1;		//角度
extern short gyrox1,gyroy1,gyroz1;	//陀螺仪--角速度
extern short aacx1,aacy1,aacz1;		//加速度
extern float xaw,yaw,zaw;   //陀螺仪数据采集
extern float Gx,Gy,Gz;
extern float gz;
extern int cx;
extern int cy;
extern int l;



extern float target_z;
extern float Turn_out;
extern float
 Pos_angle_KP,
 Pos_angle_KI,
 Pos_angle_KD;
extern uint8_t S1,S2,S3,S4,S5,S6,S7,S8,S9,S10,S11,S12;
extern int turn_flag;
extern int car_speed;
extern int line_speed;


#define pi 3.1415926f


#define SYSTEM_SUPPORT_OS		0		//定义系统文件夹是否支持UCOS
																	    
	 
//位带操作,实现51类似的GPIO控制功能
//具体实现思想,参考<<CM3权威指南>>第五章(87页~92页).
//注意：F407是M4内核，位带操作原理与M3相同，但寄存器地址不同
#define BITBAND(addr, bitnum) ((addr & 0xF0000000)+0x2000000+((addr &0xFFFFF)<<5)+(bitnum<<2)) 
#define MEM_ADDR(addr)  *((volatile unsigned long *)(addr)) 
#define BIT_ADDR(addr, bitnum)   MEM_ADDR(BITBAND(addr, bitnum)) 

// F407 GPIO寄存器地址（正确地址）
// ODR地址 = GPIOx_BASE + 0x14
// IDR地址 = GPIOx_BASE + 0x10
#define GPIOA_ODR_Addr    (GPIOA_BASE + 0x14)  // 0x40020014
#define GPIOB_ODR_Addr    (GPIOB_BASE + 0x14)  // 0x40020414
#define GPIOC_ODR_Addr    (GPIOC_BASE + 0x14)  // 0x40020814
#define GPIOD_ODR_Addr    (GPIOD_BASE + 0x14)  // 0x40020C14
#define GPIOE_ODR_Addr    (GPIOE_BASE + 0x14)  // 0x40021014
#define GPIOF_ODR_Addr    (GPIOF_BASE + 0x14)  // 0x40021414
#define GPIOG_ODR_Addr    (GPIOG_BASE + 0x14)  // 0x40021814
#define GPIOH_ODR_Addr    (GPIOH_BASE + 0x14)  // 0x40021C14
#define GPIOI_ODR_Addr    (GPIOI_BASE + 0x14)  // 0x40022014

#define GPIOA_IDR_Addr    (GPIOA_BASE + 0x10)  // 0x40020010
#define GPIOB_IDR_Addr    (GPIOB_BASE + 0x10)  // 0x40020410
#define GPIOC_IDR_Addr    (GPIOC_BASE + 0x10)  // 0x40020810
#define GPIOD_IDR_Addr    (GPIOD_BASE + 0x10)  // 0x40020C10
#define GPIOE_IDR_Addr    (GPIOE_BASE + 0x10)  // 0x40021010
#define GPIOF_IDR_Addr    (GPIOF_BASE + 0x10)  // 0x40021410
#define GPIOG_IDR_Addr    (GPIOG_BASE + 0x10)  // 0x40021810
#define GPIOH_IDR_Addr    (GPIOH_BASE + 0x10)  // 0x40021C10
#define GPIOI_IDR_Addr    (GPIOI_BASE + 0x10)  // 0x40022010

// IO口操作,只对单一的IO口!
// 确保n的值小于16!
#define PAout(n)   BIT_ADDR(GPIOA_ODR_Addr, n)  // 输出 
#define PAin(n)    BIT_ADDR(GPIOA_IDR_Addr, n)  // 输入 

#define PBout(n)   BIT_ADDR(GPIOB_ODR_Addr, n)  // 输出 
#define PBin(n)    BIT_ADDR(GPIOB_IDR_Addr, n)  // 输入 

#define PCout(n)   BIT_ADDR(GPIOC_ODR_Addr, n)  // 输出 
#define PCin(n)    BIT_ADDR(GPIOC_IDR_Addr, n)  // 输入 

#define PDout(n)   BIT_ADDR(GPIOD_ODR_Addr, n)  // 输出 
#define PDin(n)    BIT_ADDR(GPIOD_IDR_Addr, n)  // 输入 

#define PEout(n)   BIT_ADDR(GPIOE_ODR_Addr, n)  // 输出 
#define PEin(n)    BIT_ADDR(GPIOE_IDR_Addr, n)  // 输入

#define PFout(n)   BIT_ADDR(GPIOF_ODR_Addr, n)  // 输出 
#define PFin(n)    BIT_ADDR(GPIOF_IDR_Addr, n)  // 输入

#define PGout(n)   BIT_ADDR(GPIOG_ODR_Addr, n)  // 输出 
#define PGin(n)    BIT_ADDR(GPIOG_IDR_Addr, n)  // 输入

#define PHout(n)   BIT_ADDR(GPIOH_ODR_Addr, n)  // 输出 
#define PHin(n)    BIT_ADDR(GPIOH_IDR_Addr, n)  // 输入

#define PIout(n)   BIT_ADDR(GPIOI_ODR_Addr, n)  // 输出 
#define PIin(n)    BIT_ADDR(GPIOI_IDR_Addr, n)  // 输入

/////////////////////////////////////////////////////////////////
// Ex_NVIC_Config专用定义
#define GPIO_A 0
#define GPIO_B 1
#define GPIO_C 2
#define GPIO_D 3
#define GPIO_E 4
#define GPIO_F 5
#define GPIO_G 6 
#define GPIO_H 7
#define GPIO_I 8

#define FTIR   1  // 下降沿触发
#define RTIR   2  // 上升沿触发

/* sys_nvic_ex_config专用宏定义 */
#define SYS_GPIO_FTIR               1       /* 下降沿触发 */
#define SYS_GPIO_RTIR               2       /* 上升沿触发 */
#define SYS_GPIO_BTIR               3       /* 任意边沿触发 */

/* GPIO设置专用宏定义 */
#define SYS_GPIO_MODE_IN            0       /* 普通输入模式 */
#define SYS_GPIO_MODE_OUT           1       /* 普通输出模式 */
#define SYS_GPIO_MODE_AF            2       /* AF功能模式 */
#define SYS_GPIO_MODE_AIN           3       /* 模拟输入模式 */

#define SYS_GPIO_SPEED_LOW          0       /* GPIO速度(低速,2M) */
#define SYS_GPIO_SPEED_MID          1       /* GPIO速度(中速,25M) */
#define SYS_GPIO_SPEED_FAST         2       /* GPIO速度(快速,50M) */
#define SYS_GPIO_SPEED_HIGH         3       /* GPIO速度(高速,100M) */

#define SYS_GPIO_PUPD_NONE          0       /* 不带上下拉 */
#define SYS_GPIO_PUPD_PU            1       /* 上拉 */
#define SYS_GPIO_PUPD_PD            2       /* 下拉 */
#define SYS_GPIO_PUPD_RES           3       /* 保留 */

#define SYS_GPIO_OTYPE_PP           0       /* 推挽输出 */
#define SYS_GPIO_OTYPE_OD           1       /* 开漏输出 */

/* GPIO引脚位置宏定义  */
#define SYS_GPIO_PIN0               1<<0
#define SYS_GPIO_PIN1               1<<1
#define SYS_GPIO_PIN2               1<<2
#define SYS_GPIO_PIN3               1<<3
#define SYS_GPIO_PIN4               1<<4
#define SYS_GPIO_PIN5               1<<5
#define SYS_GPIO_PIN6               1<<6
#define SYS_GPIO_PIN7               1<<7
#define SYS_GPIO_PIN8               1<<8
#define SYS_GPIO_PIN9               1<<9
#define SYS_GPIO_PIN10              1<<10
#define SYS_GPIO_PIN11              1<<11
#define SYS_GPIO_PIN12              1<<12
#define SYS_GPIO_PIN13              1<<13
#define SYS_GPIO_PIN14              1<<14
#define SYS_GPIO_PIN15              1<<15



//JTAG模式设置定义
#define JTAG_SWD_DISABLE   0X02
#define SWD_ENABLE         0X01
#define JTAG_SWD_ENABLE    0X00	   
void NVIC_Config(void);

////以下为汇编函数
//void WFI_SET(void);		//执行WFI指令
//void INTX_DISABLE(void);//关闭所有中断
//void INTX_ENABLE(void);	//开启所有中断
//void MSR_MSP(u32 addr);	//设置堆栈地址


#endif 

