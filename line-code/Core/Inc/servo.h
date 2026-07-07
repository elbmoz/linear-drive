#ifndef SERVO_H
#define SERVO_H

#include "stm32f1xx_hal.h"
#include "bsp_config.h"

void Servo_Init(TIM_HandleTypeDef *htim);
void Servo_SetAngle(float angle_deg);
void Servo_ZSetAngle(float angle_deg);
void Servo_ZCenter(void);

#endif
