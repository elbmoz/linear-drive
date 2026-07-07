#ifndef LIMIT_SWITCH_H
#define LIMIT_SWITCH_H

#include "stm32f1xx_hal.h"
#include "bsp_config.h"

typedef struct
{
    uint8_t x_pressed;
    uint8_t y_pressed;
} LimitSwitch_State_t;

void LimitSwitch_Init(void);
void LimitSwitch_Task(void);
LimitSwitch_State_t LimitSwitch_GetState(void);

#endif
