#include "gimbal_jy60_comp.h"
#include "JY60.h"
#include "Emm_V5.h"
#include "Delay.h"
#include "openmv.h"

#define GIMBAL_JY60_X_ADDR            1U
#define GIMBAL_JY60_X_POS_DIR         0U
#define GIMBAL_JY60_X_NEG_DIR         1U
#define GIMBAL_JY60_Y_ADDR            3U
#define GIMBAL_JY60_Y_POS_DIR         0U
#define GIMBAL_JY60_Y_NEG_DIR         1U
#define GIMBAL_JY60_X_VEL             25U
#define GIMBAL_JY60_X_ACC             80U
#define GIMBAL_JY60_Y_VEL             8U
#define GIMBAL_JY60_Y_ACC             80U
#define GIMBAL_JY60_PULSE_PER_DEG     8.89f
#define GIMBAL_JY60_KP                0.25f
#define GIMBAL_JY60_DEAD_ZONE_DEG     0.30f
#define GIMBAL_JY60_MAX_PULSE         60U
#define GIMBAL_CAM_TARGET_X           340
#define GIMBAL_CAM_TARGET_Y           275
#define GIMBAL_CAM_DEAD_ZONE_X        8
#define GIMBAL_CAM_DEAD_ZONE_Y        8
#define GIMBAL_CAM_X_KP               0.40f
#define GIMBAL_CAM_Y_KP               0.18f
#define GIMBAL_CAM_X_MAX_PULSE        35
#define GIMBAL_CAM_Y_MAX_PULSE        20

static uint8_t gimbal_jy60_zero_ready = 0U;
static float gimbal_jy60_target_yaw = 0.0f;
static float gimbal_jy60_error_yaw = 0.0f;
static uint32_t gimbal_jy60_last_frame_count = 0U;
static int32_t gimbal_jy60_last_pulse = 0;
static int32_t gimbal_cam_error_x = 0;
static int32_t gimbal_cam_error_y = 0;
static int32_t gimbal_cam_pulse_x = 0;
static int32_t gimbal_cam_pulse_y = 0;

static float Gimbal_JY60Comp_Normalize(float angle)
{
    while (angle > 180.0f)
    {
        angle -= 360.0f;
    }
    while (angle < -180.0f)
    {
        angle += 360.0f;
    }
    return angle;
}

static int32_t Gimbal_JY60Comp_LimitPulse(int32_t pulse, int32_t max_pulse)
{
    if (pulse > max_pulse)
    {
        return max_pulse;
    }
    if (pulse < -max_pulse)
    {
        return -max_pulse;
    }
    return pulse;
}

static void Gimbal_JY60Comp_MoveX(int32_t pulse)
{
    uint8_t dir;
    uint32_t clk;

    if (pulse == 0)
    {
        return;
    }

    if (pulse > 0)
    {
        dir = GIMBAL_JY60_X_POS_DIR;
        clk = (uint32_t)pulse;
    }
    else
    {
        dir = GIMBAL_JY60_X_NEG_DIR;
        clk = (uint32_t)(-pulse);
    }

    Emm_V5_Pos_Control(GIMBAL_JY60_X_ADDR, dir, GIMBAL_JY60_X_VEL, GIMBAL_JY60_X_ACC, clk, 0, 0);
    delay_ms(1);
}

static void Gimbal_JY60Comp_MoveY(int32_t pulse)
{
    uint8_t dir;
    uint32_t clk;

    if (pulse == 0)
    {
        return;
    }

    if (pulse > 0)
    {
        dir = GIMBAL_JY60_Y_POS_DIR;
        clk = (uint32_t)pulse;
    }
    else
    {
        dir = GIMBAL_JY60_Y_NEG_DIR;
        clk = (uint32_t)(-pulse);
    }

    Emm_V5_Pos_Control(GIMBAL_JY60_Y_ADDR, dir, GIMBAL_JY60_Y_VEL, GIMBAL_JY60_Y_ACC, clk, 0, 0);
    delay_ms(1);
}

static int32_t Gimbal_JY60Comp_CalcYawPulse(void)
{
    JY60_DataTypeDef jy60_data;
    float abs_error;
    int32_t pulse;

    JY60_GetData(&jy60_data);
    if (jy60_data.angle_valid == 0U)
    {
        return 0;
    }

    if (jy60_data.frame_count == gimbal_jy60_last_frame_count)
    {
        return 0;
    }
    gimbal_jy60_last_frame_count = jy60_data.frame_count;

    if (gimbal_jy60_zero_ready == 0U)
    {
        gimbal_jy60_target_yaw = jy60_data.yaw;
        gimbal_jy60_error_yaw = 0.0f;
        gimbal_jy60_last_pulse = 0;
        gimbal_jy60_zero_ready = 1U;
        return 0;
    }

    gimbal_jy60_error_yaw = Gimbal_JY60Comp_Normalize(jy60_data.yaw - gimbal_jy60_target_yaw);
    if ((gimbal_jy60_error_yaw > -GIMBAL_JY60_DEAD_ZONE_DEG) &&
        (gimbal_jy60_error_yaw < GIMBAL_JY60_DEAD_ZONE_DEG))
    {
        gimbal_jy60_last_pulse = 0;
        return 0;
    }

    if (gimbal_jy60_error_yaw > 0.0f)
    {
        abs_error = gimbal_jy60_error_yaw;
        pulse = -(int32_t)(abs_error * GIMBAL_JY60_PULSE_PER_DEG * GIMBAL_JY60_KP + 0.5f);
    }
    else
    {
        abs_error = -gimbal_jy60_error_yaw;
        pulse = (int32_t)(abs_error * GIMBAL_JY60_PULSE_PER_DEG * GIMBAL_JY60_KP + 0.5f);
    }

    pulse = Gimbal_JY60Comp_LimitPulse(pulse, (int32_t)GIMBAL_JY60_MAX_PULSE);
    gimbal_jy60_last_pulse = pulse;
    return pulse;
}

void Gimbal_JY60Comp_Reset(void)
{
    gimbal_jy60_zero_ready = 0U;
    gimbal_jy60_target_yaw = 0.0f;
    gimbal_jy60_error_yaw = 0.0f;
    gimbal_jy60_last_frame_count = 0U;
    gimbal_jy60_last_pulse = 0;
    gimbal_cam_error_x = 0;
    gimbal_cam_error_y = 0;
    gimbal_cam_pulse_x = 0;
    gimbal_cam_pulse_y = 0;
}

void Gimbal_JY60Comp_Update(void)
{
    Gimbal_JY60Comp_MoveX(Gimbal_JY60Comp_CalcYawPulse());
}

void Gimbal_JY60Cam_Update(void)
{
    int32_t yaw_pulse;
    int32_t x_pulse;
    int32_t y_pulse;

    yaw_pulse = Gimbal_JY60Comp_CalcYawPulse();

    if ((data_received_flag != 0U) && (l != 0))
    {
        gimbal_cam_error_x = cx - GIMBAL_CAM_TARGET_X;
        gimbal_cam_error_y = cy - GIMBAL_CAM_TARGET_Y;

        if ((gimbal_cam_error_x > -GIMBAL_CAM_DEAD_ZONE_X) &&
            (gimbal_cam_error_x < GIMBAL_CAM_DEAD_ZONE_X))
        {
            gimbal_cam_error_x = 0;
        }
        if ((gimbal_cam_error_y > -GIMBAL_CAM_DEAD_ZONE_Y) &&
            (gimbal_cam_error_y < GIMBAL_CAM_DEAD_ZONE_Y))
        {
            gimbal_cam_error_y = 0;
        }

        gimbal_cam_pulse_x = -(int32_t)((float)gimbal_cam_error_x * GIMBAL_CAM_X_KP);
        gimbal_cam_pulse_y = (int32_t)((float)gimbal_cam_error_y * GIMBAL_CAM_Y_KP);
        gimbal_cam_pulse_x = Gimbal_JY60Comp_LimitPulse(gimbal_cam_pulse_x, GIMBAL_CAM_X_MAX_PULSE);
        gimbal_cam_pulse_y = Gimbal_JY60Comp_LimitPulse(gimbal_cam_pulse_y, GIMBAL_CAM_Y_MAX_PULSE);
        data_received_flag = 0U;
    }
    else
    {
        gimbal_cam_pulse_x = 0;
        gimbal_cam_pulse_y = 0;
    }

    x_pulse = Gimbal_JY60Comp_LimitPulse(yaw_pulse + gimbal_cam_pulse_x,
                                        (int32_t)GIMBAL_JY60_MAX_PULSE);
    y_pulse = gimbal_cam_pulse_y;

    Gimbal_JY60Comp_MoveX(x_pulse);
    Gimbal_JY60Comp_MoveY(y_pulse);
}

float Gimbal_JY60Comp_GetTargetYaw(void)
{
    return gimbal_jy60_target_yaw;
}

float Gimbal_JY60Comp_GetErrorYaw(void)
{
    return gimbal_jy60_error_yaw;
}

int32_t Gimbal_JY60Comp_GetLastPulse(void)
{
    return gimbal_jy60_last_pulse;
}

int32_t Gimbal_JY60Cam_GetErrorX(void)
{
    return gimbal_cam_error_x;
}

int32_t Gimbal_JY60Cam_GetErrorY(void)
{
    return gimbal_cam_error_y;
}

int32_t Gimbal_JY60Cam_GetPulseX(void)
{
    return gimbal_cam_pulse_x;
}

int32_t Gimbal_JY60Cam_GetPulseY(void)
{
    return gimbal_cam_pulse_y;
}
