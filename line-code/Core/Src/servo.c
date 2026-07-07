#include "servo.h"

static TIM_HandleTypeDef *g_servo_tim = NULL;

static uint32_t Servo_AngleToPulse(float angle_deg)
{
    float ratio = 0.0f;
    float pulse = 0.0f;

    if (angle_deg < BSP_SERVO_MIN_ANGLE_DEG)
    {
        angle_deg = BSP_SERVO_MIN_ANGLE_DEG;
    }
    if (angle_deg > BSP_SERVO_MAX_ANGLE_DEG)
    {
        angle_deg = BSP_SERVO_MAX_ANGLE_DEG;
    }

    ratio = (angle_deg - BSP_SERVO_MIN_ANGLE_DEG) / (BSP_SERVO_MAX_ANGLE_DEG - BSP_SERVO_MIN_ANGLE_DEG);
    pulse = ((float)BSP_SERVO_MIN_PULSE_US) + ratio * ((float)(BSP_SERVO_MAX_PULSE_US - BSP_SERVO_MIN_PULSE_US));
    return (uint32_t)pulse;
}

void Servo_Init(TIM_HandleTypeDef *htim)
{
    g_servo_tim = htim;
    HAL_TIM_PWM_Start(g_servo_tim, BSP_SERVO_PWM_CHANNEL);
    Servo_SetAngle(BSP_SERVO_DEFAULT_ANGLE_DEG);
}

void Servo_SetAngle(float angle_deg)
{
    uint32_t pulse = Servo_AngleToPulse(angle_deg);
    __HAL_TIM_SET_COMPARE(g_servo_tim, BSP_SERVO_PWM_CHANNEL, pulse);
}

void Servo_ZSetAngle(float angle_deg)
{
    Servo_SetAngle(angle_deg);
}

void Servo_ZCenter(void)
{
    Servo_SetAngle(BSP_SERVO_DEFAULT_ANGLE_DEG);
}
