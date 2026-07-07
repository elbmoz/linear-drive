#include "ztd.h"

// 串口句柄指针
static UART_HandleTypeDef *motor_huart = NULL;
#define CMD_TIMEOUT 1000000000  // 命令超时时间(ms)

/**
  * @brief 初始化电机控制模块
  * @param huart: 用于通信的UART句柄指针
  */
void Motor_Init(UART_HandleTypeDef *huart) {
    motor_huart = huart;
}

/**
  * @brief 电机使能控制
  * @param address: 电机地址 (1-255)
  * @param state: 电机状态 (MOTOR_ENABLE 或 MOTOR_DISABLE)
  * @param SNF: 多机运行（SNF_ENABLE或SNF_DISENABLE)
  */
void Motor_Enable(uint8_t address, MotorState state,SNFMODE SNF) {
    uint8_t cmd[] = {address, 0xF3, 0xAB, state, SNF, 0x6B};
    HAL_UART_Transmit(motor_huart, cmd, sizeof(cmd), CMD_TIMEOUT);
}

/**
  * @brief 速度模式控制
  * @param address: 电机地址 (1-255)
  * @param dir: 方向 (DIRECTION_POSITIVE 或 DIRECTION_NEGATIVE)
  * @param slope: 加速度 (单位: RPM/s)
  * @param speed: 目标速度 (单位: 0.1 RPM, 例如2000.0 RPM = 20000)*/
/********************************************************************************************************
** 	   SNF:多机同步，用法:多个电机模式写SNF_ENABLE,然后调用Motor_SyncStart就可以同时启动或者关闭       ****
*********************************************************************************************************/
  
void Motor_SpeedControl(uint8_t address, MotorDirection dir, uint16_t slope, uint16_t speed, SNFMODE SNF) {
    uint8_t cmd[8] = {
        address, 
        0xF6, 
        dir,
        (uint8_t)(speed >> 8),     // 速度高字节
        (uint8_t)(speed & 0xFF),   // 速度低字节  
        (uint8_t)slope,            // 加速度档位（使用slope参数的低8位）
        (uint8_t)SNF,              // 多机同步标志
        0x6B                       // 校验字节
    };
    HAL_UART_Transmit(motor_huart, cmd, sizeof(cmd), CMD_TIMEOUT);
}

/**
  * @brief 梯形曲线位置模式控制
  * @param address: 电机地址 (1-255)
  * @param dir: 方向 (DIRECTION_POSITIVE 或 DIRECTION_NEGATIVE)
  * @param accel: 加速加速度 (单位: RPM/s)
  * @param decel: 减速加速度 (单位: RPM/s)
  * @param max_speed: 最大速度 (单位: 0.1 RPM)
  * @param position: 目标位置 (单位: 0.1度, 例如360.0度 = 3600)
  * @param mode: 位置模式 (RELATIVE_POSITION 或 ABSOLUTE_POSITION)
  */
void Motor_PositionControl(uint8_t address, MotorDirection dir, uint16_t speed, uint8_t acceleration, uint32_t pulses, PositionMode position_mode, SNFMODE SNF) {
    uint8_t cmd[13] = {
        address, 
        0xFD, 
        dir,
        (uint8_t)(speed >> 8),           // 速度高字节
        (uint8_t)(speed & 0xFF),         // 速度低字节
        acceleration,                    // 加速度档位
        (uint8_t)(pulses >> 24),         // 脉冲数字节3（最高位）
        (uint8_t)(pulses >> 16),         // 脉冲数字节2
        (uint8_t)(pulses >> 8),          // 脉冲数字节1
        (uint8_t)(pulses & 0xFF),        // 脉冲数字节0（最低位）
        position_mode,                   // 相对/绝对模式标志
        SNF,                       // 多机同步标志
        0x6B                            // 校验字节
    };
    HAL_UART_Transmit(motor_huart, cmd, sizeof(cmd), CMD_TIMEOUT);
}
/**
  * @brief 立即停止电机
  * @param address: 电机地址 (1-255)
  */
void Motor_Stop(uint8_t address,SNFMODE SNF) {
    uint8_t cmd[] = {address, 0xFE, 0x98, SNF, 0x6B};
    HAL_UART_Transmit(motor_huart, cmd, sizeof(cmd), CMD_TIMEOUT);
}

/**
  * @brief 多机同步启动
  * @param address: 电机地址 (1-255)
  */
void Motor_SyncStart(void) {
    uint8_t cmd[] = {0x00, 0xFF, 0x66, 0x6B};
    HAL_UART_Transmit(motor_huart, cmd, sizeof(cmd), CMD_TIMEOUT);
}

/*读取速度环和角度环pid，命令返回：地址 + 0x21 + 速度环和位置环 PID 参数 + 校验字
命令示例：发送 01 21 6B，正确返回 01 21 00 01 EE B0 00 07 1E D0 00 00 3C F0
00 00 00 1A 6B ，错误命令返回 01 00 EE 6B
数据解析：
44
梯形曲线位置模式位置环 Kp = 0x0001EEB0 = 126640；
直通限速位置模式位置环 Kp = 0x00071ED0 = 466640；
速度环 Kp = 0x00003CF0 = 15600；
速度环 Ki = 0x0000001A = 26
*/
void Motor_PID(uint8_t address){
	uint8_t cmd[]={address,0x21,0x6B};
}

/*读取编码器原始值
命令返回：地址 + 0x29 + 编码器原始值 + 校验字节
命令示例：发送 01 29 6B，正确返回 01 29 26 72 6B，错误命令返回 01 00 EE 6B
数据解析：编码器原始值 = 0x2672 = 9842
（注：编码器原始值一圈的数值是 0-16383，即 0-16383 表示 0-360°）
*/
void Motor_bianmaqi(uint8_t address){
	uint8_t cmd[]={address,0x29,0x6B};
}

/*令功能：读取电机位置误差
命令格式：地址 + 0x37 + 校验字节
命令返回：地址 + 0x37 + 符号 + 电机位置误差 + 校验字节
命令示例：发送 01 37 6B，正确返回 01 37 01 00 00 00 08 6B，错误命令返回 01
00 EE 6B
*/
void Motor_error(uint8_t address){
	uint8_t cmd[]={address,0x37,0x6B};
}

void Returnzero(uint8_t address,SNFMODE SNF){
	uint8_t cmd[]={address,0x9A,0x00,SNF,0x6B};
	HAL_UART_Transmit(motor_huart, cmd, sizeof(cmd), CMD_TIMEOUT);
}
