#ifndef BSP_CONFIG_H
#define BSP_CONFIG_H

#include "main.h"

/* =========================
 * 硬件资源映射（集中配置）
 * ========================= */

/* 步进电机地址定义（通过USART2下发） */
#define BSP_MOTOR_ADDR_X                 (0x01U)
#define BSP_MOTOR_ADDR_Y                 (0x02U)
#define BSP_MOTOR_ADDR_CONVEYOR         (0x03U)
#define BSP_MOTOR_ADDR_CONVEYOR_2       (0x04U)

/* 步进电机默认参数 */
#define BSP_MOTOR_DEFAULT_SPEED          (400U)
#define BSP_MOTOR_DEFAULT_ACCEL          (20U)
#define BSP_MOTOR_X_PULSE_PER_MM         (80.0f)
#define BSP_MOTOR_Y_PULSE_PER_MM         (80.0f)

/* TIM1 PWM基础参数：72MHz/(72*20000)=50Hz */
#define BSP_PWM_TIMER_FREQ_HZ            (1000000U)
#define BSP_PWM_SERVO_FREQ_HZ            (50U)
#define BSP_PWM_PERIOD_TICKS             (20000U)

/* TIM1通道分配 */
#define BSP_SERVO_PWM_CHANNEL            TIM_CHANNEL_1
#define BSP_AIR_PUMP_PWM_CHANNEL         TIM_CHANNEL_2
#define BSP_VALVE_PWM_CHANNEL            TIM_CHANNEL_3
#define BSP_EXT_PWM_CHANNEL              TIM_CHANNEL_4

/* 舵机脉宽范围（单位：us，对应20ms周期） */
#define BSP_SERVO_MIN_PULSE_US           (500U)
#define BSP_SERVO_MAX_PULSE_US           (2500U)
#define BSP_SERVO_MIN_ANGLE_DEG          (0.0f)
#define BSP_SERVO_MAX_ANGLE_DEG          (180.0f)
#define BSP_SERVO_DEFAULT_ANGLE_DEG      (90.0f)

/* 占空比通用范围 */
#define BSP_DUTY_MIN_PERCENT             (0.0f)
#define BSP_DUTY_MAX_PERCENT             (100.0f)

/* 继电器GPIO定义 */
#define BSP_WATER_PUMP_RELAY_GPIO_PORT   GPIOA
#define BSP_WATER_PUMP_RELAY_GPIO_PIN    GPIO_PIN_15
#define BSP_DC_MOTOR_RELAY_GPIO_PORT     GPIOA
#define BSP_DC_MOTOR_RELAY_GPIO_PIN      GPIO_PIN_12

/* 继电器电平定义：高电平吸合 */
#define BSP_RELAY_ACTIVE_LEVEL           GPIO_PIN_SET
#define BSP_RELAY_INACTIVE_LEVEL         GPIO_PIN_RESET

/* 限位开关GPIO定义（上拉输入，低电平触发） */
#define BSP_LIMIT_X_GPIO_PORT            GPIOB
#define BSP_LIMIT_X_GPIO_PIN             GPIO_PIN_12
#define BSP_LIMIT_Y_GPIO_PORT            GPIOB
#define BSP_LIMIT_Y_GPIO_PIN             GPIO_PIN_13
#define BSP_LIMIT_ACTIVE_LEVEL           GPIO_PIN_RESET

/* 限位去抖参数 */
#define BSP_LIMIT_SAMPLE_PERIOD_MS       (5U)
#define BSP_LIMIT_DEBOUNCE_TICKS         (4U)

/* 串口参数 */
#define BSP_SERIAL_RX_BUFFER_SIZE        (128U)
#define BSP_SERIAL_CMD_MAX_LEN           (64U)
#define BSP_SERIAL_TX_TIMEOUT_MS         (50U)
#define BSP_SERIAL_IDLE_TIMEOUT_MS       (30U)
#define BSP_SERIAL_ENABLE_ECHO           (1U)

#define BSP_IF_TIM_PWM_INSTANCE          TIM1
#define BSP_IF_SERVO_PWM_GPIO_PORT       GPIOA
#define BSP_IF_SERVO_PWM_GPIO_PIN        GPIO_PIN_8
#define BSP_IF_AIR_PWM_GPIO_PORT         GPIOA
#define BSP_IF_AIR_PWM_GPIO_PIN          GPIO_PIN_9
#define BSP_IF_VALVE_PWM_GPIO_PORT       GPIOA
#define BSP_IF_VALVE_PWM_GPIO_PIN        GPIO_PIN_10
#define BSP_IF_EXT_PWM_GPIO_PORT         GPIOA
#define BSP_IF_EXT_PWM_GPIO_PIN          GPIO_PIN_11
#define BSP_IF_WATER_RELAY_GPIO_PORT     GPIOA
#define BSP_IF_WATER_RELAY_GPIO_PIN      GPIO_PIN_15
#define BSP_IF_DC_RELAY_GPIO_PORT        GPIOA
#define BSP_IF_DC_RELAY_GPIO_PIN         GPIO_PIN_12
#define BSP_IF_LIMIT_X_GPIO_PORT         GPIOB
#define BSP_IF_LIMIT_X_GPIO_PIN          GPIO_PIN_12
#define BSP_IF_LIMIT_Y_GPIO_PORT         GPIOB
#define BSP_IF_LIMIT_Y_GPIO_PIN          GPIO_PIN_13
#define BSP_IF_STEPPER_UART_INSTANCE     USART2
#define BSP_IF_STEPPER_TX_GPIO_PORT      GPIOA
#define BSP_IF_STEPPER_TX_GPIO_PIN       GPIO_PIN_2
#define BSP_IF_STEPPER_RX_GPIO_PORT      GPIOA
#define BSP_IF_STEPPER_RX_GPIO_PIN       GPIO_PIN_3

#endif
