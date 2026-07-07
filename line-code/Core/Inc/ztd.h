#ifndef ZTD_H
#define ZTD_H

#include "stm32f1xx_hal.h"

// 定义控制命令枚举
typedef enum {
    MOTOR_DISABLE = 0x00,
    MOTOR_ENABLE = 0x01
} MotorState;

typedef enum {
    DIRECTION_POSITIVE = 0x00,
    DIRECTION_NEGATIVE = 0x01
} MotorDirection;

typedef enum {
    RELATIVE_POSITION = 0x00,
    ABSOLUTE_POSITION = 0x01
} PositionMode;

typedef enum {
	SNF_ENABLE=0x01,
	SNF_DISABLE=0x00
} SNFMODE;

// 声明控制函数
void Motor_Init(UART_HandleTypeDef *huart);//初始化
void Motor_Enable(uint8_t address, MotorState state,SNFMODE SNF);//电机使能，想用电机必须先使能
void Motor_SpeedControl(uint8_t address, MotorDirection dir, uint16_t slope, uint16_t speed,SNFMODE SNF);//速度模式
void Motor_PositionControl(uint8_t address, MotorDirection dir, uint16_t speed, uint8_t acceleration, uint32_t pulses, PositionMode position_mode, SNFMODE SNF);
void Motor_Stop(uint8_t address,SNFMODE SNF);//停下
void Motor_SyncStart(void);//同步
void Motor_PID(uint8_t address);//pid
void Motor_bianmaqi(uint8_t address);//给编码器初始值
void Motor_error(uint8_t address);//目标差值
void Returnzero(uint8_t address,SNFMODE SNF);
#endif 