#ifndef PUMP_H
#define PUMP_H

#include "stm32f1xx_hal.h"
#include "bsp_config.h"

void Pump_Init(TIM_HandleTypeDef *htim);
void Pump_SetAirState(uint8_t on);
void Pump_SetValveState(uint8_t on);
void Pump_WaterRelaySet(uint8_t on);
void Pump_DcRelaySet(uint8_t on);
void Pump_QuickSetAirState(uint8_t on);
void Pump_QuickSetValveState(uint8_t on);
void Pump_QuickAllOff(void);

#endif
