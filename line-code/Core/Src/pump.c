#include "pump.h"

static TIM_HandleTypeDef *g_pump_tim = NULL;

static uint32_t Pump_StateToCompare(uint8_t on)
{
    return (on != 0U) ? BSP_SERVO_MAX_PULSE_US : BSP_SERVO_MIN_PULSE_US;
}

void Pump_Init(TIM_HandleTypeDef *htim)
{
    g_pump_tim = htim;
    HAL_TIM_PWM_Start(g_pump_tim, BSP_AIR_PUMP_PWM_CHANNEL);
    HAL_TIM_PWM_Start(g_pump_tim, BSP_VALVE_PWM_CHANNEL);
    HAL_TIM_PWM_Start(g_pump_tim, BSP_EXT_PWM_CHANNEL);

    Pump_SetAirState(0U);
    Pump_SetValveState(0U);
    Pump_WaterRelaySet(0U);
    Pump_DcRelaySet(0U);
}

void Pump_SetAirState(uint8_t on)
{
    __HAL_TIM_SET_COMPARE(g_pump_tim, BSP_AIR_PUMP_PWM_CHANNEL, Pump_StateToCompare(on));
}

void Pump_SetValveState(uint8_t on)
{
    __HAL_TIM_SET_COMPARE(g_pump_tim, BSP_VALVE_PWM_CHANNEL, Pump_StateToCompare(on));
}

void Pump_WaterRelaySet(uint8_t on)
{
    HAL_GPIO_WritePin(BSP_WATER_PUMP_RELAY_GPIO_PORT, BSP_WATER_PUMP_RELAY_GPIO_PIN, on ? BSP_RELAY_ACTIVE_LEVEL : BSP_RELAY_INACTIVE_LEVEL);
}

void Pump_DcRelaySet(uint8_t on)
{
    HAL_GPIO_WritePin(BSP_DC_MOTOR_RELAY_GPIO_PORT, BSP_DC_MOTOR_RELAY_GPIO_PIN, on ? BSP_RELAY_ACTIVE_LEVEL : BSP_RELAY_INACTIVE_LEVEL);
}

void Pump_QuickSetAirState(uint8_t on)
{
    Pump_SetAirState(on);
}

void Pump_QuickSetValveState(uint8_t on)
{
    Pump_SetValveState(on);
}

void Pump_QuickAllOff(void)
{
    Pump_SetAirState(0U);
    Pump_SetValveState(0U);
    Pump_WaterRelaySet(0U);
    Pump_DcRelaySet(0U);
}
