#include "motor.h"
#include "delay.h"
//使能

void dianji_enable(){
	Motor_Enable(C,MOTOR_ENABLE,SNF_ENABLE);
	delay_ms(10);
	Motor_Enable(J,MOTOR_ENABLE,SNF_ENABLE);
	delay_ms(10);
	Motor_Enable(H,MOTOR_ENABLE,SNF_ENABLE);
	delay_ms(10);
	Motor_SyncStart();
	delay_ms(10);
}

void ru_speed(uint16_t slope,uint16_t speed){
	Motor_SpeedControl(C,DIRECTION_NEGATIVE,slope,speed,SNF_DISABLE);
	delay_ms(10);
}

void chu_speed(uint16_t slope,uint16_t speed){
	Motor_SpeedControl(J,DIRECTION_POSITIVE,slope,speed,SNF_DISABLE);
	delay_ms(10);
}

void feng_speed(uint16_t slope,uint16_t speed){
	Motor_SpeedControl(H,DIRECTION_POSITIVE,slope,speed,SNF_DISABLE);
	delay_ms(10);
}
void Enable(){
	Motor_Enable(LF,MOTOR_ENABLE,SNF_ENABLE);
	delay_ms(10);
	Motor_Enable(LB,MOTOR_ENABLE,SNF_ENABLE);
	delay_ms(10);
	Motor_Enable(RF,MOTOR_ENABLE,SNF_ENABLE);
	delay_ms(10);
	Motor_Enable(RB,MOTOR_ENABLE,SNF_ENABLE);
	delay_ms(10);
	Motor_SyncStart();
	delay_ms(10);
}
void fly_enable(){
	Motor_Enable(AL,MOTOR_ENABLE,SNF_ENABLE);
	delay_ms(10);
	Motor_Enable(AR,MOTOR_ENABLE,SNF_ENABLE);
	delay_ms(10);
	Motor_Enable(AM,MOTOR_ENABLE,SNF_ENABLE);
	delay_ms(10);
	Motor_SyncStart();
	delay_ms(10);
}


void zero(){
	Returnzero(LF,SNF_ENABLE);
	delay_ms(10);
	Returnzero(LF,SNF_ENABLE);
	delay_ms(10);
	Returnzero(LF,SNF_ENABLE);
	delay_ms(10);
	Returnzero(LF,SNF_ENABLE);
	delay_ms(10);
	Motor_SyncStart();
	delay_ms(10);
}
/*
 @param slope: 加速度 (单位: RPM/s)
 @param speed: 目标速度 (单位: 0.1 RPM, 例如2000.0 RPM = 20000)
*/
//速度模式直走
void Speed_RunStraight(uint16_t slope,uint16_t speed){
	Motor_SpeedControl(LF,DIRECTION_POSITIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(LB,DIRECTION_POSITIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(RF,DIRECTION_NEGATIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(RB,DIRECTION_NEGATIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SyncStart();
	delay_ms(10);
}
//速度模式后退
void Speed_RunBack(uint16_t slope,uint16_t speed){
	Motor_SpeedControl(LF,DIRECTION_NEGATIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(LB,DIRECTION_NEGATIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(RF,DIRECTION_POSITIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(RB,DIRECTION_POSITIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SyncStart();
	delay_ms(10);
}
//速度模式左横移
void Speed_RunLeft(uint16_t slope,uint16_t speed,uint16_t x){
	Motor_SpeedControl(LF,DIRECTION_POSITIVE,slope,speed/x,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(LB,DIRECTION_POSITIVE,slope,speed/x,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(RF,DIRECTION_NEGATIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(RB,DIRECTION_NEGATIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SyncStart();
	delay_ms(10);
}
//速度模式右横移
void Speed_RunRight(uint16_t slope,uint16_t speed,uint16_t x){
	Motor_SpeedControl(LF,DIRECTION_POSITIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(LB,DIRECTION_POSITIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(RF,DIRECTION_NEGATIVE,slope,speed/x,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(RB,DIRECTION_NEGATIVE,slope,speed/x,SNF_ENABLE);
	delay_ms(10);
	Motor_SyncStart();
	delay_ms(10);
}

void Speed_backLeft(uint16_t slope,uint16_t speed,uint16_t x){
	Motor_SpeedControl(LF,DIRECTION_NEGATIVE,slope,speed/x,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(LB,DIRECTION_NEGATIVE,slope,speed/x,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(RF,DIRECTION_POSITIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(RB,DIRECTION_POSITIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SyncStart();
	delay_ms(10);
}
//速度模式右横移
void Speed_backRight(uint16_t slope,uint16_t speed,uint16_t x){
	Motor_SpeedControl(LF,DIRECTION_NEGATIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(LB,DIRECTION_NEGATIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(RF,DIRECTION_POSITIVE,slope,speed/x,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(RB,DIRECTION_POSITIVE,slope,speed/x,SNF_ENABLE);
	delay_ms(10);
	Motor_SyncStart();
	delay_ms(10);
}
//速度模式左转
void Speed_TurnLeft(uint16_t slope,uint16_t speed){
	Motor_SpeedControl(LF,DIRECTION_NEGATIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(LB,DIRECTION_NEGATIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(RF,DIRECTION_NEGATIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(RB,DIRECTION_NEGATIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SyncStart();
	delay_ms(10);
}
//速度模式右转
void Speed_TurnRight(uint16_t slope,uint16_t speed){
	Motor_SpeedControl(LF,DIRECTION_POSITIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(LB,DIRECTION_POSITIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(RF,DIRECTION_POSITIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SpeedControl(RB,DIRECTION_POSITIVE,slope,speed,SNF_ENABLE);
	delay_ms(10);
	Motor_SyncStart();
	delay_ms(10);
}
//位置模式直行
void Pos_RunStraight(uint16_t acc,uint16_t maxspeed,uint32_t step){
	//HWT101_Clear();
	//double step=calculate_motor_rotation(bot,degrees);
	Motor_PositionControl(LF,DIRECTION_POSITIVE,maxspeed,acc,step,RELATIVE_POSITION,SNF_ENABLE);
	delay_ms(10);
	Motor_PositionControl(LB,DIRECTION_POSITIVE,maxspeed,acc,step,RELATIVE_POSITION,SNF_ENABLE);
	delay_ms(10);
	Motor_PositionControl(RF,DIRECTION_NEGATIVE,maxspeed,acc,step,RELATIVE_POSITION,SNF_ENABLE);
	delay_ms(10);
	Motor_PositionControl(RB,DIRECTION_NEGATIVE,maxspeed,acc,step,RELATIVE_POSITION,SNF_ENABLE);
	delay_ms(10);
	Motor_SyncStart();
	delay_ms(10);
}
//位置模式后退
void Pos_RunBack(uint16_t acc,uint16_t maxspeed,uint32_t step){
	//HWT101_Clear();
	//double step=calculate_motor_rotation(bot,degrees);
	Motor_PositionControl(LF,DIRECTION_NEGATIVE,maxspeed,acc,step,RELATIVE_POSITION,SNF_ENABLE);
	delay_ms(10);
	Motor_PositionControl(LB,DIRECTION_NEGATIVE,maxspeed,acc,step,RELATIVE_POSITION,SNF_ENABLE);
	delay_ms(10);
	Motor_PositionControl(RF,DIRECTION_POSITIVE,maxspeed,acc,step,RELATIVE_POSITION,SNF_ENABLE);
	delay_ms(10);
	Motor_PositionControl(RB,DIRECTION_POSITIVE,maxspeed,acc,step,RELATIVE_POSITION,SNF_ENABLE);
	delay_ms(10);
	Motor_SyncStart();
	delay_ms(10);
}


// 差速转弯函数
void DifferentialTurn(uint16_t base_speed, uint8_t acceleration, uint32_t base_pulses, 
                     float turn_ratio, TurnDirection turn_dir) {
    
    // 计算内外轮速度差
    uint16_t inner_speed = (uint16_t)(base_speed * (1.0f - turn_ratio));
    uint16_t outer_speed = (uint16_t)(base_speed * (1.0f + turn_ratio));
    
    // 计算内外轮脉冲数差
    uint32_t inner_pulses = (uint32_t)(base_pulses * (1.0f - turn_ratio));
    uint32_t outer_pulses = (uint32_t)(base_pulses * (1.0f + turn_ratio));
    
    if (turn_dir == TURN_LEFT) {
        // 左转：左轮为内侧，右轮为外侧
        
        // 控制左轮（内侧）- 较低速度，较少脉冲
        Motor_PositionControl(MOTOR_FL, DIRECTION_POSITIVE, inner_speed, acceleration, inner_pulses, RELATIVE_POSITION, SNF_ENABLE);
		delay_ms(10);
        Motor_PositionControl(MOTOR_RL, DIRECTION_POSITIVE, inner_speed, acceleration, inner_pulses, RELATIVE_POSITION, SNF_ENABLE);
		delay_ms(10);
        // 控制右轮（外侧）- 较高速度，较多脉冲
        Motor_PositionControl(MOTOR_FR, DIRECTION_NEGATIVE, outer_speed, acceleration, outer_pulses, RELATIVE_POSITION, SNF_ENABLE);
		delay_ms(10);
        Motor_PositionControl(MOTOR_RR, DIRECTION_NEGATIVE, outer_speed, acceleration, outer_pulses, RELATIVE_POSITION, SNF_ENABLE);
		delay_ms(10);
		Motor_SyncStart();
		delay_ms(10);
    } 
    else { // TURN_RIGHT
        // 右转：右轮为内侧，左轮为外侧

        // 控制右轮（内侧）- 较低速度，较少脉冲
        Motor_PositionControl(MOTOR_FR, DIRECTION_POSITIVE, inner_speed, acceleration, inner_pulses, RELATIVE_POSITION, SNF_ENABLE);
		delay_ms(10);
        Motor_PositionControl(MOTOR_RR, DIRECTION_POSITIVE, inner_speed, acceleration, inner_pulses, RELATIVE_POSITION, SNF_ENABLE);
		delay_ms(10);
        
        // 控制左轮（外侧）- 较高速度，较多脉冲
        Motor_PositionControl(MOTOR_FL, DIRECTION_NEGATIVE, outer_speed, acceleration, outer_pulses, RELATIVE_POSITION, SNF_ENABLE);
		delay_ms(10);
        Motor_PositionControl(MOTOR_RL, DIRECTION_NEGATIVE, outer_speed, acceleration, outer_pulses, RELATIVE_POSITION, SNF_ENABLE);
		delay_ms(10);
		Motor_SyncStart();
		delay_ms(10);
    }
}
////位置模式左横移
//void Pos_RunLeft(uint16_t acc,uint16_t decel,uint16_t maxspeed,uint32_t step){
//	//HWT101_Clear();
//	//double step=calculate_motor_rotation(bot,degrees);
//	Motor_PositionControl(LF,DIRECTION_NEGATIVE,acc,decel,maxspeed,step,RELATIVE_POSITION,SNF_ENABLE);
//	delay_ms(10);
//	Motor_PositionControl(LB,DIRECTION_POSITIVE,acc,decel,maxspeed,step,RELATIVE_POSITION,SNF_ENABLE);
//	delay_ms(10);
//	Motor_PositionControl(RF,DIRECTION_NEGATIVE,acc,decel,maxspeed,step,RELATIVE_POSITION,SNF_ENABLE);
//	delay_ms(10);
//	Motor_PositionControl(RB,DIRECTION_POSITIVE,acc,decel,maxspeed,step,RELATIVE_POSITION,SNF_ENABLE);
//	delay_ms(10);
//	Motor_SyncStart();
//	delay_ms(10);
//}
////位置模式右横移
//void Pos_RunRight(uint16_t acc,uint16_t decel,uint16_t maxspeed,uint32_t step){
//	//HWT101_Clear();
//	//double step=calculate_motor_rotation(bot,degrees);
//	Motor_PositionControl(LF,DIRECTION_POSITIVE,acc,decel,maxspeed,step,RELATIVE_POSITION,SNF_ENABLE);
//	delay_ms(10);
//	Motor_PositionControl(LB,DIRECTION_NEGATIVE,acc,decel,maxspeed,step,RELATIVE_POSITION,SNF_ENABLE);
//	delay_ms(10);
//	Motor_PositionControl(RF,DIRECTION_POSITIVE,acc,decel,maxspeed,step,RELATIVE_POSITION,SNF_ENABLE);
//	delay_ms(10);
//	Motor_PositionControl(RB,DIRECTION_NEGATIVE,acc,decel,maxspeed,step,RELATIVE_POSITION,SNF_ENABLE);
//	delay_ms(10);
//	Motor_SyncStart();
//	delay_ms(10);
//}

//
/*
@param degrees:角度,例如30（30度）
*/
////左转
//void TurnLeft(uint16_t acc,uint16_t decel,uint16_t maxspeed,uint32_t degrees){
//	//HWT101_Clear();
//	Motor_PositionControl(LF,DIRECTION_NEGATIVE,acc,decel,maxspeed,degrees,RELATIVE_POSITION,SNF_ENABLE);
//	delay_ms(10);
//	Motor_PositionControl(LB,DIRECTION_NEGATIVE,acc,decel,maxspeed,degrees,RELATIVE_POSITION,SNF_ENABLE);
//	delay_ms(10);
//	Motor_PositionControl(RF,DIRECTION_NEGATIVE,acc,decel,maxspeed,degrees,RELATIVE_POSITION,SNF_ENABLE);
//	delay_ms(10);
//	Motor_PositionControl(RB,DIRECTION_NEGATIVE,acc,decel,maxspeed,degrees,RELATIVE_POSITION,SNF_ENABLE);
//	delay_ms(10);
//	Motor_SyncStart();
//	delay_ms(10);
//}
////右转
//void TurnRight(uint16_t acc,uint16_t decel,uint16_t maxspeed,uint32_t degrees){
//	//HWT101_Clear();
//	Motor_PositionControl(LF,DIRECTION_POSITIVE,acc,decel,maxspeed,degrees,RELATIVE_POSITION,SNF_ENABLE);
//	delay_ms(10);
//	Motor_PositionControl(LB,DIRECTION_POSITIVE,acc,decel,maxspeed,degrees,RELATIVE_POSITION,SNF_ENABLE);
//	delay_ms(10);
//	Motor_PositionControl(RF,DIRECTION_POSITIVE,acc,decel,maxspeed,degrees,RELATIVE_POSITION,SNF_ENABLE);
//	delay_ms(10);
//	Motor_PositionControl(RB,DIRECTION_POSITIVE,acc,decel,maxspeed,degrees,RELATIVE_POSITION,SNF_ENABLE);
//	delay_ms(10);
//	Motor_SyncStart();
//	delay_ms(10);
//}

//停下
void Stop_car(){
	Motor_Stop(LF,SNF_ENABLE);
	delay_ms(10);
	Motor_Stop(LB,SNF_ENABLE);
	delay_ms(10);
	Motor_Stop(RF,SNF_ENABLE);
	delay_ms(10);
	Motor_Stop(RB,SNF_ENABLE);
	delay_ms(10);
	Motor_SyncStart();
	delay_ms(10);
}

void fly_left(uint16_t slope,uint16_t speed){
	Motor_SpeedControl(AL,DIRECTION_POSITIVE,slope,speed,SNF_DISABLE);
	delay_ms(10);
}

void fly_right(uint16_t slope,uint16_t speed){
	Motor_SpeedControl(AL,DIRECTION_NEGATIVE,slope,speed,SNF_DISABLE);
	delay_ms(10);
}

void fly_up(uint16_t slope,uint16_t speed){
	Motor_SpeedControl(AR,DIRECTION_POSITIVE,slope,speed,SNF_DISABLE);
	delay_ms(10);
}

void fly_down(uint16_t slope,uint16_t speed){
	Motor_SpeedControl(AR,DIRECTION_NEGATIVE,slope,speed,SNF_DISABLE);
	delay_ms(10);
}

void fly_pos_down(uint16_t acc,uint16_t maxspeed,uint32_t step){
	Motor_PositionControl(AR,DIRECTION_NEGATIVE,maxspeed,acc,step,RELATIVE_POSITION,SNF_DISABLE);
	delay_ms(10);
}

void fly_pos_up(uint16_t acc,uint16_t maxspeed,uint32_t step){
	Motor_PositionControl(AR,DIRECTION_POSITIVE,maxspeed,acc,step,RELATIVE_POSITION,SNF_DISABLE);
	delay_ms(10);
}
void fly_x_stop()
{
	Motor_Stop(AL,SNF_DISABLE);
	delay_ms(10);
}

void fly_y_stop()
{
	Motor_Stop(AR,SNF_DISABLE);
	delay_ms(10);
}

void bi_up(uint16_t acc,uint16_t maxspeed,uint32_t step){
	Motor_PositionControl(AM,DIRECTION_POSITIVE,maxspeed,acc,step,RELATIVE_POSITION,SNF_DISABLE);
	delay_ms(10);
}

void bi_down(uint16_t acc,uint16_t maxspeed,uint32_t step){
	Motor_PositionControl(AM,DIRECTION_NEGATIVE,maxspeed,acc,step,RELATIVE_POSITION,SNF_DISABLE);
	delay_ms(10);
}

void bi_stop(){
	Motor_Stop(AM,SNF_DISABLE);
	delay_ms(10);
}
//机械臂动作
//机械臂同步后退
//void Syn_MoveBack(uint16_t acc,uint16_t decel,uint16_t maxspeed,uint32_t step){
//	Motor_PositionControl(AL,DIRECTION_POSITIVE,acc,decel,maxspeed,step,RELATIVE_POSITION,SNF_ENABLE);
//	delay_ms(10);
//	Motor_PositionControl(AR,DIRECTION_NEGATIVE,acc,decel,maxspeed,step,RELATIVE_POSITION,SNF_ENABLE);
//	delay_ms(10);
//	Motor_SyncStart();
//	delay_ms(10);
//}

////机械臂同步前进
//void Syn_MoveStraight(uint16_t acc,uint16_t decel,uint16_t maxspeed,uint32_t step){
//	Motor_PositionControl(AL,DIRECTION_NEGATIVE,acc,decel,maxspeed,step,RELATIVE_POSITION,SNF_ENABLE);
//	delay_ms(10);
//	Motor_PositionControl(AR,DIRECTION_POSITIVE,acc,decel,maxspeed,step,RELATIVE_POSITION,SNF_ENABLE);
//	delay_ms(10);
//	Motor_SyncStart();
//	delay_ms(10);
//}

////中间横杆左移
//void Middle_MoveLeft(uint16_t acc,uint16_t decel,uint16_t maxspeed,uint32_t step){
//	Motor_PositionControl(AM,DIRECTION_POSITIVE,acc,decel,maxspeed,step,RELATIVE_POSITION,SNF_DISABLE);
//	delay_ms(10);
//}

////中间横杆右移
//void Middle_MoveRight(uint16_t acc,uint16_t decel,uint16_t maxspeed,uint32_t step){
//	Motor_PositionControl(AM,DIRECTION_NEGATIVE,acc,decel,maxspeed,step,RELATIVE_POSITION,SNF_DISABLE);
//	delay_ms(10);
//}

static MotorModuleMotion_t g_axis_motion[2] =
{
    {0.0f, BSP_MOTOR_DEFAULT_SPEED, BSP_MOTOR_DEFAULT_ACCEL},
    {0.0f, BSP_MOTOR_DEFAULT_SPEED, BSP_MOTOR_DEFAULT_ACCEL}
};

static float g_axis_pulse_per_mm[2] =
{
    BSP_MOTOR_X_PULSE_PER_MM,
    BSP_MOTOR_Y_PULSE_PER_MM
};

static uint8_t MotorModule_AxisToAddress(MotorModuleAxis axis)
{
    return (axis == MOTOR_MODULE_AXIS_Y) ? BSP_MOTOR_ADDR_Y : BSP_MOTOR_ADDR_X;
}

static uint32_t MotorModule_DistanceToPulse(MotorModuleAxis axis, float distance_mm)
{
    float pulses_f = distance_mm * g_axis_pulse_per_mm[(uint8_t)axis];
    if (pulses_f >= 0.0f)
    {
        return (uint32_t)(pulses_f + 0.5f);
    }
    return (uint32_t)(-pulses_f + 0.5f);
}

void MotorModule_Init(UART_HandleTypeDef *huart_stepper)
{
    Motor_Init(huart_stepper);
    Motor_Enable(BSP_MOTOR_ADDR_X, MOTOR_ENABLE, SNF_DISABLE);
    delay_ms(2);
    Motor_Enable(BSP_MOTOR_ADDR_Y, MOTOR_ENABLE, SNF_DISABLE);
    delay_ms(2);
    Motor_Enable(BSP_MOTOR_ADDR_CONVEYOR, MOTOR_ENABLE, SNF_DISABLE);
    delay_ms(2);
    Motor_Enable(BSP_MOTOR_ADDR_CONVEYOR_2, MOTOR_ENABLE, SNF_DISABLE);
    delay_ms(2);
}

void MotorModule_XMovePulse(int32_t pulses, uint16_t speed, uint8_t accel)
{
    MotorDirection dir = (pulses >= 0) ? DIRECTION_POSITIVE : DIRECTION_NEGATIVE;
    uint32_t abs_pulse = (pulses >= 0) ? (uint32_t)pulses : (uint32_t)(-pulses);
    if (abs_pulse == 0U)
    {
        return;
    }
    Motor_PositionControl(BSP_MOTOR_ADDR_X, dir, speed, accel, abs_pulse, RELATIVE_POSITION, SNF_DISABLE);
}

void MotorModule_YMovePulse(int32_t pulses, uint16_t speed, uint8_t accel)
{
    MotorDirection dir = (pulses >= 0) ? DIRECTION_NEGATIVE : DIRECTION_POSITIVE;
    uint32_t abs_pulse = (pulses >= 0) ? (uint32_t)pulses : (uint32_t)(-pulses);
    if (abs_pulse == 0U)
    {
        return;
    }
    Motor_PositionControl(BSP_MOTOR_ADDR_Y, dir, speed, accel, abs_pulse, RELATIVE_POSITION, SNF_DISABLE);
}

void MotorModule_XRunContinuous(int8_t direction_sign, uint16_t speed, uint8_t accel)
{
    MotorDirection dir;
    if (direction_sign == 0)
    {
        MotorModule_XStop();
        return;
    }
    dir = (direction_sign > 0) ? DIRECTION_POSITIVE : DIRECTION_NEGATIVE;
    Motor_SpeedControl(BSP_MOTOR_ADDR_X, dir, accel, speed, SNF_DISABLE);
}

void MotorModule_YRunContinuous(int8_t direction_sign, uint16_t speed, uint8_t accel)
{
    MotorDirection dir;
    if (direction_sign == 0)
    {
        MotorModule_YStop();
        return;
    }
    dir = (direction_sign > 0) ? DIRECTION_NEGATIVE : DIRECTION_POSITIVE;
    Motor_SpeedControl(BSP_MOTOR_ADDR_Y, dir, accel, speed, SNF_DISABLE);
}

void MotorModule_ConveyorRun(uint16_t speed, uint8_t accel)
{
    if (speed == 0U)
    {
        MotorModule_ConveyorStop();
        return;
    }
    Motor_SpeedControl(BSP_MOTOR_ADDR_CONVEYOR, DIRECTION_POSITIVE, accel, speed, SNF_DISABLE);
}

void MotorModule_Conveyor2Run(uint16_t speed, uint8_t accel)
{
    if (speed == 0U)
    {
        MotorModule_Conveyor2Stop();
        return;
    }
    Motor_SpeedControl(BSP_MOTOR_ADDR_CONVEYOR_2, DIRECTION_POSITIVE, accel, speed, SNF_DISABLE);
}

void MotorModule_XStop(void)
{
    Motor_Stop(BSP_MOTOR_ADDR_X, SNF_DISABLE);
}

void MotorModule_YStop(void)
{
    Motor_Stop(BSP_MOTOR_ADDR_Y, SNF_DISABLE);
}

void MotorModule_ConveyorStop(void)
{
    Motor_Stop(BSP_MOTOR_ADDR_CONVEYOR, SNF_DISABLE);
}

void MotorModule_Conveyor2Stop(void)
{
    Motor_Stop(BSP_MOTOR_ADDR_CONVEYOR_2, SNF_DISABLE);
}

void MotorModule_StopAll(void)
{
    MotorModule_XStop();
    delay_ms(2);
    MotorModule_YStop();
    delay_ms(2);
    MotorModule_ConveyorStop();
    delay_ms(2);
    MotorModule_Conveyor2Stop();
}

void MotorModule_SetAxisPulsePerMm(MotorModuleAxis axis, float pulse_per_mm)
{
    if ((axis != MOTOR_MODULE_AXIS_X) && (axis != MOTOR_MODULE_AXIS_Y))
    {
        return;
    }
    if (pulse_per_mm <= 0.0f)
    {
        return;
    }
    g_axis_pulse_per_mm[(uint8_t)axis] = pulse_per_mm;
}

void MotorModule_SetAxisMotion(MotorModuleAxis axis, float distance_mm, uint16_t speed, uint8_t accel)
{
    if ((axis != MOTOR_MODULE_AXIS_X) && (axis != MOTOR_MODULE_AXIS_Y))
    {
        return;
    }
    g_axis_motion[(uint8_t)axis].distance_mm = distance_mm;
    g_axis_motion[(uint8_t)axis].speed = speed;
    g_axis_motion[(uint8_t)axis].accel = accel;
}

void MotorModule_MoveAxis(MotorModuleAxis axis)
{
    MotorDirection dir;
    uint32_t abs_pulse;
    uint8_t address;
    MotorModuleMotion_t motion;

    if ((axis != MOTOR_MODULE_AXIS_X) && (axis != MOTOR_MODULE_AXIS_Y))
    {
        return;
    }

    motion = g_axis_motion[(uint8_t)axis];
    abs_pulse = MotorModule_DistanceToPulse(axis, motion.distance_mm);
    if (abs_pulse == 0U)
    {
        return;
    }

    dir = (motion.distance_mm >= 0.0f) ? DIRECTION_POSITIVE : DIRECTION_NEGATIVE;
    if (axis == MOTOR_MODULE_AXIS_Y)
    {
        dir = (dir == DIRECTION_POSITIVE) ? DIRECTION_NEGATIVE : DIRECTION_POSITIVE;
    }
    address = MotorModule_AxisToAddress(axis);
    Motor_PositionControl(address, dir, motion.speed, motion.accel, abs_pulse, RELATIVE_POSITION, SNF_DISABLE);
}

void MotorModule_QuickMoveX(float distance_mm, uint16_t speed, uint8_t accel)
{
    MotorModule_SetAxisMotion(MOTOR_MODULE_AXIS_X, distance_mm, speed, accel);
    MotorModule_MoveAxis(MOTOR_MODULE_AXIS_X);
}

void MotorModule_QuickMoveY(float distance_mm, uint16_t speed, uint8_t accel)
{
    MotorModule_SetAxisMotion(MOTOR_MODULE_AXIS_Y, distance_mm, speed, accel);
    MotorModule_MoveAxis(MOTOR_MODULE_AXIS_Y);
}
