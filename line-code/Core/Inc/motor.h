#ifndef MOTOR_H
#define MOTOR_H
#include "stm32f1xx_hal.h"
#include "ztd.h"
#include "bsp_config.h"


#define LF 0x01
#define RF 0x02
#define LB 0x03
#define RB 0x04
#define AL 0x05
#define AR 0x06
#define AM 0x07
// 定义四轮电机地址
#define MOTOR_FL 0x01  // 前左轮
#define MOTOR_FR 0x02  // 前右轮
#define MOTOR_RL 0x03  // 后左轮
#define MOTOR_RR 0x04  // 后右轮

#define C 0x01//入口传送带
#define J 0x02//出口传送带
#define H 0x03//封口
// 转弯方向枚举
typedef enum {
    TURN_LEFT,
    TURN_RIGHT
} TurnDirection;

typedef enum
{
    MOTOR_MODULE_AXIS_X = 0,
    MOTOR_MODULE_AXIS_Y = 1
} MotorModuleAxis;

typedef struct
{
    float distance_mm;
    uint16_t speed;
    uint8_t accel;
} MotorModuleMotion_t;
void Enable();
void dianji_enable();
void ru_speed(uint16_t slope,uint16_t speed);
void chu_speed(uint16_t slope,uint16_t speed);
void feng_speed(uint16_t slope,uint16_t speed);
void fly_enable();
void Speed_RunStraight(uint16_t slope,uint16_t speed);
void Speed_RunBack(uint16_t slope,uint16_t speed);
void Speed_RunLeft(uint16_t slope,uint16_t speed,uint16_t x);
void Speed_RunRight(uint16_t slope,uint16_t speed,uint16_t x);
void Speed_TurnLeft(uint16_t slope,uint16_t speed);
void Speed_TurnRight(uint16_t slope,uint16_t speed);
void Pos_TurnLeft(uint16_t slope,uint16_t speed);
void DifferentialTurn(uint16_t base_speed, uint8_t acceleration, uint32_t base_pulses, 
                     float turn_ratio, TurnDirection turn_dir);
void Pos_TurnRight(uint16_t slope,uint16_t speed);
void Pos_RunStraight(uint16_t acc,uint16_t maxspeed,uint32_t step);
void Pos_RunBack(uint16_t acc,uint16_t maxspeed,uint32_t step);
void Pos_RunLeft(uint16_t acc,uint16_t decel,uint16_t maxspeed,uint32_t step);
void Pos_RunRight(uint16_t acc,uint16_t decel,uint16_t maxspeed,uint32_t step);
void Stop_car();
void zero();
void Syn_MoveStraight(uint16_t acc,uint16_t decel,uint16_t maxspeed,uint32_t step);
void Syn_MoveBack(uint16_t acc,uint16_t decel,uint16_t maxspeed,uint32_t step);
void Middle_MoveLeft(uint16_t acc,uint16_t decel,uint16_t maxspeed,uint32_t step);
void Middle_MoveRight(uint16_t acc,uint16_t decel,uint16_t maxspeed,uint32_t step);
void fly_left(uint16_t slope,uint16_t speed);
void fly_right(uint16_t slope,uint16_t speed);
void fly_down(uint16_t slope,uint16_t speed);
void fly_up(uint16_t slope,uint16_t speed);
void fly_x_stop();
void fly_y_stop();
void bi_up(uint16_t acc,uint16_t maxspeed,uint32_t step);
void bi_down(uint16_t acc,uint16_t maxspeed,uint32_t step);
void bi_stop();
void fly_pos_down(uint16_t acc,uint16_t maxspeed,uint32_t step);
void fly_pos_up(uint16_t acc,uint16_t maxspeed,uint32_t step);
void Speed_backLeft(uint16_t slope,uint16_t speed,uint16_t x);
void Speed_backRight(uint16_t slope,uint16_t speed,uint16_t x);

/* 三轴机构步进控制接口（基于已有串口底层驱动ztd） */
void MotorModule_Init(UART_HandleTypeDef *huart_stepper);
void MotorModule_XMovePulse(int32_t pulses, uint16_t speed, uint8_t accel);
void MotorModule_YMovePulse(int32_t pulses, uint16_t speed, uint8_t accel);
void MotorModule_XRunContinuous(int8_t direction_sign, uint16_t speed, uint8_t accel);
void MotorModule_YRunContinuous(int8_t direction_sign, uint16_t speed, uint8_t accel);
void MotorModule_ConveyorRun(uint16_t speed, uint8_t accel);
void MotorModule_Conveyor2Run(uint16_t speed, uint8_t accel);
void MotorModule_XStop(void);
void MotorModule_YStop(void);
void MotorModule_ConveyorStop(void);
void MotorModule_Conveyor2Stop(void);
void MotorModule_StopAll(void);
void MotorModule_SetAxisPulsePerMm(MotorModuleAxis axis, float pulse_per_mm);
void MotorModule_SetAxisMotion(MotorModuleAxis axis, float distance_mm, uint16_t speed, uint8_t accel);
void MotorModule_MoveAxis(MotorModuleAxis axis);
void MotorModule_QuickMoveX(float distance_mm, uint16_t speed, uint8_t accel);
void MotorModule_QuickMoveY(float distance_mm, uint16_t speed, uint8_t accel);
#endif
