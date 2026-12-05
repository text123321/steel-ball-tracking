#include "JY60.h"
#include "UART2.h"

#define JY60_FRAME_HEAD        0x55U
#define JY60_FRAME_ACC         0x51U
#define JY60_FRAME_GYRO        0x52U
#define JY60_FRAME_ANGLE       0x53U
#define JY60_FRAME_LEN         11U

static volatile JY60_DataTypeDef JY60_Data;
static uint8_t JY60_Frame[JY60_FRAME_LEN];
static uint8_t JY60_FrameIndex = 0;

static int16_t JY60_GetInt16(uint8_t low, uint8_t high)
{
	return (int16_t)((uint16_t)low | ((uint16_t)high << 8));
}

static uint8_t JY60_CheckSum(uint8_t *frame)
{
	uint8_t i;
	uint8_t sum = 0;

	for(i = 0; i < (JY60_FRAME_LEN - 1U); i++)
	{
		sum += frame[i];
	}

	return sum;
}

static void JY60_ParseFrame(uint8_t *frame)
{
	int16_t raw_x = JY60_GetInt16(frame[2], frame[3]);
	int16_t raw_y = JY60_GetInt16(frame[4], frame[5]);
	int16_t raw_z = JY60_GetInt16(frame[6], frame[7]);
	int16_t raw_temp = JY60_GetInt16(frame[8], frame[9]);

	if(frame[1] == JY60_FRAME_ACC)
	{
		JY60_Data.ax = (float)raw_x * 16.0f / 32768.0f;
		JY60_Data.ay = (float)raw_y * 16.0f / 32768.0f;
		JY60_Data.az = (float)raw_z * 16.0f / 32768.0f;
		JY60_Data.temp = (float)raw_temp / 100.0f;
		JY60_Data.acc_valid = 1;
	}
	else if(frame[1] == JY60_FRAME_GYRO)
	{
		JY60_Data.gx = (float)raw_x * 2000.0f / 32768.0f;
		JY60_Data.gy = (float)raw_y * 2000.0f / 32768.0f;
		JY60_Data.gz = (float)raw_z * 2000.0f / 32768.0f;
		JY60_Data.temp = (float)raw_temp / 100.0f;
		JY60_Data.gyro_valid = 1;
	}
	else if(frame[1] == JY60_FRAME_ANGLE)
	{
		JY60_Data.roll = (float)raw_x * 180.0f / 32768.0f;
		JY60_Data.pitch = (float)raw_y * 180.0f / 32768.0f;
		JY60_Data.yaw = (float)raw_z * 180.0f / 32768.0f;
		if(JY60_Data.yaw < 0.0f)
		{
			JY60_Data.yaw += 360.0f;
		}
		JY60_Data.temp = (float)raw_temp / 100.0f;
		JY60_Data.angle_valid = 1;
	}
	else
	{
		return;
	}

	JY60_Data.frame_count++;
}

void JY60_Init(uint32_t baud)
{
	JY60_FrameIndex = 0;
	JY60_Data.ax = 0.0f;
	JY60_Data.ay = 0.0f;
	JY60_Data.az = 0.0f;
	JY60_Data.gx = 0.0f;
	JY60_Data.gy = 0.0f;
	JY60_Data.gz = 0.0f;
	JY60_Data.roll = 0.0f;
	JY60_Data.pitch = 0.0f;
	JY60_Data.yaw = 0.0f;
	JY60_Data.temp = 0.0f;
	JY60_Data.frame_count = 0;
	JY60_Data.acc_valid = 0;
	JY60_Data.gyro_valid = 0;
	JY60_Data.angle_valid = 0;

	Usart2Init(baud);
}

void JY60_ReceiveByte(uint8_t data)
{
	if(JY60_FrameIndex == 0U)
	{
		if(data != JY60_FRAME_HEAD)
		{
			return;
		}
	}
	else if(JY60_FrameIndex == 1U)
	{
		if((data != JY60_FRAME_ACC) && (data != JY60_FRAME_GYRO) && (data != JY60_FRAME_ANGLE))
		{
			JY60_FrameIndex = 0;
			return;
		}
	}

	JY60_Frame[JY60_FrameIndex++] = data;

	if(JY60_FrameIndex >= JY60_FRAME_LEN)
	{
		if(JY60_CheckSum(JY60_Frame) == JY60_Frame[JY60_FRAME_LEN - 1U])
		{
			JY60_ParseFrame(JY60_Frame);
		}
		JY60_FrameIndex = 0;
	}
}

float yaw;
float gz,az,ax,ay,gx,gy,jb;

void JY60_GetData(JY60_DataTypeDef *data)
{
	if(data == 0)
	{
		return;
	}

	ax=data->ax = JY60_Data.ax;
	ay=data->ay = JY60_Data.ay;
	az=data->az = JY60_Data.az;
	gx=data->gx = JY60_Data.gx;
	jb=data->gy = JY60_Data.gy;
	gz=data->gz = JY60_Data.gz;
	data->roll = JY60_Data.roll;
	data->pitch = JY60_Data.pitch;
	data->yaw = JY60_Data.yaw;
	yaw = JY60_Data.yaw;
	data->temp = JY60_Data.temp;
	data->frame_count = JY60_Data.frame_count;
	data->acc_valid = JY60_Data.acc_valid;
	data->gyro_valid = JY60_Data.gyro_valid;
	data->angle_valid = JY60_Data.angle_valid;
	

}

uint8_t JY60_AngleIsValid(void)
{
	return JY60_Data.angle_valid;
}
