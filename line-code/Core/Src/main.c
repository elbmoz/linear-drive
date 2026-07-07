/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "bsp_config.h"
#include "serial.h"
#include "motor.h"
#include "servo.h"
#include "pump.h"
#include "limit_switch.h"
#include "delay.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  APP_STATE_IDLE = 0,
  APP_STATE_RUNNING,
  APP_STATE_LIMIT_ALARM
} App_State_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 中文调试开关（UTF-8 编码） */
#define APP_ENABLE_SERIAL_COMMAND (1U)                  /* 串口命令开关：1使能串口控制 */
#define APP_HOME_SPEED (600U)                           /* 回零寻限位速度 */
#define APP_HOME_ACCEL (10U)                            /* 回零寻限位加速度 */
#define APP_HOME_BACKOFF_PULSE (400U)                   /* 回零触发后退开脉冲数 */
#define APP_HOME_X_SEEK_DIR (DIRECTION_NEGATIVE)        /* X轴回零寻限位方向 */
#define APP_HOME_Y_SEEK_DIR (DIRECTION_NEGATIVE)        /* Y轴回零寻限位方向 */
#define APP_HOME_POLL_MS (5U)                           /* 回零轮询周期(ms) */
#define APP_HOME_SEEK_TIMEOUT_MS (10000U)               /* 回零寻限位超时(ms) */
#define APP_HOME_RELEASE_TIMEOUT_MS (2000U)             /* 回零退开限位超时(ms) */
#define APP_Z_PICK_UP_ANGLE_DEG (180.0f)
#define APP_Z_PUT_DOWN_ANGLE_DEG (20.0f)
#define APP_BT_CONTINUOUS_SPEED (900U)
#define APP_BT_CONTINUOUS_ACCEL (10U)
#define APP_BT_JOG_PULSE (720U)
#define APP_BT_CONVEYOR_MIN_SPEED (100U)
#define APP_BT_CONVEYOR_MAX_SPEED (5000U)
#define APP_USART1_ENABLE_DELAY_MS (5000U)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;                                /* I2C1句柄 */

TIM_HandleTypeDef htim1;                                /* TIM1句柄（PWM输出） */

UART_HandleTypeDef huart1;                              /* USART1句柄（主串口） */
UART_HandleTypeDef huart2;                              /* USART2句柄（步进电机驱动） */

/* USER CODE BEGIN PV */
static App_State_t g_app_state = APP_STATE_IDLE;        /* 应用状态机当前状态 */
static LimitSwitch_State_t g_limit_state = {0};         /* 限位开关状态缓存 */
static char g_cmd_buffer[BSP_SERIAL_CMD_MAX_LEN];       /* 串口命令接收缓存 */
static uint16_t g_bt_conveyor_speed = BSP_MOTOR_DEFAULT_SPEED;
static uint16_t g_bt_conveyor2_speed = BSP_MOTOR_DEFAULT_SPEED;
static uint8_t g_bt_conveyor_enabled = 0U;
static uint8_t g_bt_conveyor2_enabled = 0U;
static uint8_t g_uart1_ready = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static void App_InitModules(void);
static void App_TaskScheduler(void);
static void App_HandleCommand(const char *cmd);
static void App_HandleBluetoothCommand(const char *cmd);
static void App_TryEnableUart1(void);
static void App_UpdateSafetyState(void);
static void App_HomeAxis(MotorModuleAxis axis);
static void App_HomeXY(void);
static void App_UpdateRunStateByConveyor(void);
static void App_StartConveyor(void);
static void App_StopConveyor(void);
static void App_StartConveyor2(void);
static void App_StopConveyor2(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void App_InitModules(void)
{
  MotorModule_Init(&huart2);
  Servo_Init(&htim1);
  Servo_ZSetAngle(APP_Z_PICK_UP_ANGLE_DEG);
  Pump_Init(&htim1);
  LimitSwitch_Init();
}

static void App_TryEnableUart1(void)
{
#if APP_ENABLE_SERIAL_COMMAND
  if (g_uart1_ready != 0U)
  {
    return;
  }

  if (HAL_GetTick() < APP_USART1_ENABLE_DELAY_MS)
  {
    return;
  }

  MX_USART1_UART_Init();
  Serial_Init(&huart1, &huart2);
  g_uart1_ready = 1U;
  Serial_SendHost("SYS:READY\r\n");
#endif
}

static void App_UpdateSafetyState(void)
{
  static LimitSwitch_State_t s_prev_limit_state = {0};
  g_limit_state = LimitSwitch_GetState();

  if ((g_limit_state.x_pressed != 0U) && (s_prev_limit_state.x_pressed == 0U))
  {
    MotorModule_XStop();
    g_app_state = APP_STATE_LIMIT_ALARM;
  }

  if ((g_limit_state.y_pressed != 0U) && (s_prev_limit_state.y_pressed == 0U))
  {
    MotorModule_YStop();
    g_app_state = APP_STATE_LIMIT_ALARM;
  }

  s_prev_limit_state = g_limit_state;
}

static void App_HomeAxis(MotorModuleAxis axis)
{
  uint8_t address;
  uint8_t pressed = 0U;
  uint8_t hit_limit = 0U;
  uint32_t start_tick = 0U;
  MotorDirection home_dir;
  MotorDirection seek_dir;
  int32_t backoff_pulse;

  if ((axis != MOTOR_MODULE_AXIS_X) && (axis != MOTOR_MODULE_AXIS_Y))
  {
    return;
  }

  address = (axis == MOTOR_MODULE_AXIS_X) ? BSP_MOTOR_ADDR_X : BSP_MOTOR_ADDR_Y;
  home_dir = (axis == MOTOR_MODULE_AXIS_X) ? APP_HOME_X_SEEK_DIR : APP_HOME_Y_SEEK_DIR;
  seek_dir = home_dir;
  if (axis == MOTOR_MODULE_AXIS_Y)
  {
    seek_dir = (home_dir == DIRECTION_POSITIVE) ? DIRECTION_NEGATIVE : DIRECTION_POSITIVE;
  }
  backoff_pulse = (home_dir == DIRECTION_NEGATIVE) ? (int32_t)APP_HOME_BACKOFF_PULSE : -(int32_t)APP_HOME_BACKOFF_PULSE;

  LimitSwitch_Task();
  g_limit_state = LimitSwitch_GetState();
  pressed = (axis == MOTOR_MODULE_AXIS_X) ? g_limit_state.x_pressed : g_limit_state.y_pressed;

  if (pressed != 0U)
  {
    if (axis == MOTOR_MODULE_AXIS_X)
    {
      MotorModule_XMovePulse(backoff_pulse, APP_HOME_SPEED, APP_HOME_ACCEL);
    }
    else
    {
      MotorModule_YMovePulse(backoff_pulse, APP_HOME_SPEED, APP_HOME_ACCEL);
    }

    start_tick = HAL_GetTick();
    while ((HAL_GetTick() - start_tick) < APP_HOME_RELEASE_TIMEOUT_MS)
    {
      LimitSwitch_Task();
      g_limit_state = LimitSwitch_GetState();
      pressed = (axis == MOTOR_MODULE_AXIS_X) ? g_limit_state.x_pressed : g_limit_state.y_pressed;
      if (pressed == 0U)
      {
        break;
      }
      delay_ms(APP_HOME_POLL_MS);
    }
  }

  Motor_SpeedControl(address, seek_dir, APP_HOME_ACCEL, APP_HOME_SPEED, SNF_DISABLE);
  start_tick = HAL_GetTick();
  while ((HAL_GetTick() - start_tick) < APP_HOME_SEEK_TIMEOUT_MS)
  {
    LimitSwitch_Task();
    g_limit_state = LimitSwitch_GetState();
    pressed = (axis == MOTOR_MODULE_AXIS_X) ? g_limit_state.x_pressed : g_limit_state.y_pressed;
    if (pressed != 0U)
    {
      hit_limit = 1U;
      break;
    }
    delay_ms(APP_HOME_POLL_MS);
  }

  if (axis == MOTOR_MODULE_AXIS_X)
  {
    MotorModule_XStop();
  }
  else
  {
    MotorModule_YStop();
  }
  delay_ms(20);

  if (hit_limit != 0U)
  {
    Returnzero(address, SNF_DISABLE);
    delay_ms(20);

    if (axis == MOTOR_MODULE_AXIS_X)
    {
      MotorModule_XMovePulse(backoff_pulse, APP_HOME_SPEED, APP_HOME_ACCEL);
    }
    else
    {
      MotorModule_YMovePulse(backoff_pulse, APP_HOME_SPEED, APP_HOME_ACCEL);
    }

    start_tick = HAL_GetTick();
    while ((HAL_GetTick() - start_tick) < APP_HOME_RELEASE_TIMEOUT_MS)
    {
      LimitSwitch_Task();
      g_limit_state = LimitSwitch_GetState();
      pressed = (axis == MOTOR_MODULE_AXIS_X) ? g_limit_state.x_pressed : g_limit_state.y_pressed;
      if (pressed == 0U)
      {
        break;
      }
      delay_ms(APP_HOME_POLL_MS);
    }
  }
}

static void App_HomeXY(void)
{
  App_HomeAxis(MOTOR_MODULE_AXIS_Y);
  delay_ms(30);
  App_HomeAxis(MOTOR_MODULE_AXIS_X);
  g_app_state = APP_STATE_IDLE;
}

static void App_UpdateRunStateByConveyor(void)
{
  if (g_app_state == APP_STATE_LIMIT_ALARM)
  {
    return;
  }

  if ((g_bt_conveyor_enabled != 0U) || (g_bt_conveyor2_enabled != 0U))
  {
    g_app_state = APP_STATE_RUNNING;
  }
  else
  {
    g_app_state = APP_STATE_IDLE;
  }
}

static void App_StartConveyor(void)
{
  MotorModule_ConveyorRun(g_bt_conveyor_speed, BSP_MOTOR_DEFAULT_ACCEL);
  g_bt_conveyor_enabled = 1U;
  App_UpdateRunStateByConveyor();
}

static void App_StopConveyor(void)
{
  MotorModule_ConveyorStop();
  g_bt_conveyor_enabled = 0U;
  App_UpdateRunStateByConveyor();
}

static void App_StartConveyor2(void)
{
  MotorModule_Conveyor2Run(g_bt_conveyor2_speed, BSP_MOTOR_DEFAULT_ACCEL);
  g_bt_conveyor2_enabled = 1U;
  App_UpdateRunStateByConveyor();
}

static void App_StopConveyor2(void)
{
  MotorModule_Conveyor2Stop();
  g_bt_conveyor2_enabled = 0U;
  App_UpdateRunStateByConveyor();
}

static void App_HandleBluetoothCommand(const char *cmd)
{
  long pulse = 0;
  long speed_value = 0;
  char dir = 0;
  char tx_msg[48];

  if (sscanf(cmd, "X%ld", &pulse) == 1)
  {
    if ((pulse < 0) && (g_limit_state.x_pressed != 0U))
    {
      Serial_SendHost("ELX\r\n");
      return;
    }
    MotorModule_XMovePulse((int32_t)pulse, BSP_MOTOR_DEFAULT_SPEED, BSP_MOTOR_DEFAULT_ACCEL);
    g_app_state = APP_STATE_RUNNING;
    Serial_SendHost("OK\r\n");
    return;
  }

  if (sscanf(cmd, "Y%ld", &pulse) == 1)
  {
    if ((pulse < 0) && (g_limit_state.y_pressed != 0U))
    {
      Serial_SendHost("ELY\r\n");
      return;
    }
    MotorModule_YMovePulse((int32_t)pulse, BSP_MOTOR_DEFAULT_SPEED, BSP_MOTOR_DEFAULT_ACCEL);
    g_app_state = APP_STATE_RUNNING;
    Serial_SendHost("OK\r\n");
    return;
  }

  if (strcmp(cmd, "H") == 0)
  {
    App_HomeXY();
    Serial_SendHost("OK\r\n");
    return;
  }

  if (sscanf(cmd, "XC%c", &dir) == 1)
  {
    if ((dir == '-') && (g_limit_state.x_pressed != 0U))
    {
      Serial_SendHost("ELX\r\n");
      return;
    }
    if (dir == '+')
    {
      MotorModule_XMovePulse((int32_t)APP_BT_JOG_PULSE, APP_BT_CONTINUOUS_SPEED, APP_BT_CONTINUOUS_ACCEL);
      g_app_state = APP_STATE_RUNNING;
      Serial_SendHost("OK\r\n");
      return;
    }
    if (dir == '-')
    {
      MotorModule_XMovePulse(-(int32_t)APP_BT_JOG_PULSE, APP_BT_CONTINUOUS_SPEED, APP_BT_CONTINUOUS_ACCEL);
      g_app_state = APP_STATE_RUNNING;
      Serial_SendHost("OK\r\n");
      return;
    }
    if (dir == '0')
    {
      MotorModule_XStop();
      g_app_state = APP_STATE_IDLE;
      Serial_SendHost("OK\r\n");
      return;
    }
    Serial_SendHost("ER\r\n");
    return;
  }

  if (sscanf(cmd, "YC%c", &dir) == 1)
  {
    if ((dir == '-') && (g_limit_state.y_pressed != 0U))
    {
      Serial_SendHost("ELY\r\n");
      return;
    }
    if (dir == '+')
    {
      MotorModule_YMovePulse((int32_t)APP_BT_JOG_PULSE, APP_BT_CONTINUOUS_SPEED, APP_BT_CONTINUOUS_ACCEL);
      g_app_state = APP_STATE_RUNNING;
      Serial_SendHost("OK\r\n");
      return;
    }
    if (dir == '-')
    {
      MotorModule_YMovePulse(-(int32_t)APP_BT_JOG_PULSE, APP_BT_CONTINUOUS_SPEED, APP_BT_CONTINUOUS_ACCEL);
      g_app_state = APP_STATE_RUNNING;
      Serial_SendHost("OK\r\n");
      return;
    }
    if (dir == '0')
    {
      MotorModule_YStop();
      g_app_state = APP_STATE_IDLE;
      Serial_SendHost("OK\r\n");
      return;
    }
    Serial_SendHost("ER\r\n");
    return;
  }

  if (sscanf(cmd, "XV%c", &dir) == 1)
  {
    if ((dir == '-') && (g_limit_state.x_pressed != 0U))
    {
      Serial_SendHost("ELX\r\n");
      return;
    }
    if (dir == '+')
    {
      MotorModule_XRunContinuous(1, APP_BT_CONTINUOUS_SPEED, APP_BT_CONTINUOUS_ACCEL);
      g_app_state = APP_STATE_RUNNING;
      Serial_SendHost("OK\r\n");
      return;
    }
    if (dir == '-')
    {
      MotorModule_XRunContinuous(-1, APP_BT_CONTINUOUS_SPEED, APP_BT_CONTINUOUS_ACCEL);
      g_app_state = APP_STATE_RUNNING;
      Serial_SendHost("OK\r\n");
      return;
    }
    if (dir == '0')
    {
      MotorModule_XRunContinuous(0, 0, 0);
      g_app_state = APP_STATE_IDLE;
      Serial_SendHost("OK\r\n");
      return;
    }
    Serial_SendHost("ER\r\n");
    return;
  }

  if (sscanf(cmd, "YV%c", &dir) == 1)
  {
    if ((dir == '-') && (g_limit_state.y_pressed != 0U))
    {
      Serial_SendHost("ELY\r\n");
      return;
    }
    if (dir == '+')
    {
      MotorModule_YRunContinuous(1, APP_BT_CONTINUOUS_SPEED, APP_BT_CONTINUOUS_ACCEL);
      g_app_state = APP_STATE_RUNNING;
      Serial_SendHost("OK\r\n");
      return;
    }
    if (dir == '-')
    {
      MotorModule_YRunContinuous(-1, APP_BT_CONTINUOUS_SPEED, APP_BT_CONTINUOUS_ACCEL);
      g_app_state = APP_STATE_RUNNING;
      Serial_SendHost("OK\r\n");
      return;
    }
    if (dir == '0')
    {
      MotorModule_YRunContinuous(0, 0, 0);
      g_app_state = APP_STATE_IDLE;
      Serial_SendHost("OK\r\n");
      return;
    }
    Serial_SendHost("ER\r\n");
    return;
  }

  if (strcmp(cmd, "G") == 0)
  {
    /* 一键抓取：z轴下降、关闭电磁阀、打开气泵，延时，z轴回升 */
    Servo_ZSetAngle(APP_Z_PUT_DOWN_ANGLE_DEG);
    delay_ms(500);
    Pump_SetValveState(0U);
    Pump_SetAirState(1U);
    delay_ms(500);
    Servo_ZSetAngle(APP_Z_PICK_UP_ANGLE_DEG);
    Serial_SendHost("OK\r\n");
    return;
  }

  if (strcmp(cmd, "D") == 0)
  {
    /* 一键丢弃：关闭气泵，打开电磁阀 */
    Pump_SetAirState(0U);
    Pump_SetValveState(1U);
    Serial_SendHost("OK\r\n");
    return;
  }

  if (sscanf(cmd, "CB%c", &dir) == 1)
  {
    if (dir == '1')
    {
      App_StartConveyor();
      Serial_SendHost("OK\r\n");
      return;
    }
    if (dir == '0')
    {
      App_StopConveyor();
      Serial_SendHost("OK\r\n");
      return;
    }
    Serial_SendHost("ER\r\n");
    return;
  }

  if (sscanf(cmd, "C2B%c", &dir) == 1)
  {
    if (dir == '1')
    {
      App_StartConveyor2();
      Serial_SendHost("OK\r\n");
      return;
    }
    if (dir == '0')
    {
      App_StopConveyor2();
      Serial_SendHost("OK\r\n");
      return;
    }
    Serial_SendHost("ER\r\n");
    return;
  }

  if (sscanf(cmd, "CS%ld", &speed_value) == 1)
  {
    if ((speed_value < (long)APP_BT_CONVEYOR_MIN_SPEED) || (speed_value > (long)APP_BT_CONVEYOR_MAX_SPEED))
    {
      Serial_SendHost("ESC\r\n");
      return;
    }
    g_bt_conveyor_speed = (uint16_t)speed_value;
    if (g_bt_conveyor_enabled != 0U)
    {
      MotorModule_ConveyorRun(g_bt_conveyor_speed, BSP_MOTOR_DEFAULT_ACCEL);
    }
    Serial_SendHost("OK\r\n");
    return;
  }

  if (sscanf(cmd, "C2S%ld", &speed_value) == 1)
  {
    if ((speed_value < (long)APP_BT_CONVEYOR_MIN_SPEED) || (speed_value > (long)APP_BT_CONVEYOR_MAX_SPEED))
    {
      Serial_SendHost("ESC\r\n");
      return;
    }
    g_bt_conveyor2_speed = (uint16_t)speed_value;
    if (g_bt_conveyor2_enabled != 0U)
    {
      MotorModule_Conveyor2Run(g_bt_conveyor2_speed, BSP_MOTOR_DEFAULT_ACCEL);
    }
    Serial_SendHost("OK\r\n");
    return;
  }

  if (sscanf(cmd, "WR%c", &dir) == 1)
  {
    if (dir == '1')
    {
      Pump_WaterRelaySet(1U);
      Serial_SendHost("OK\r\n");
      return;
    }
    if (dir == '0')
    {
      Pump_WaterRelaySet(0U);
      Serial_SendHost("OK\r\n");
      return;
    }
    Serial_SendHost("ER\r\n");
    return;
  }

  if (sscanf(cmd, "DR%c", &dir) == 1)
  {
    if (dir == '1')
    {
      Pump_DcRelaySet(1U);
      Serial_SendHost("OK\r\n");
      return;
    }
    if (dir == '0')
    {
      Pump_DcRelaySet(0U);
      Serial_SendHost("OK\r\n");
      return;
    }
    Serial_SendHost("ER\r\n");
    return;
  }

  if (strcmp(cmd, "S") == 0)
  {
    App_StopConveyor();
    App_StopConveyor2();
    MotorModule_StopAll();
    g_app_state = APP_STATE_IDLE;
    Serial_SendHost("OK\r\n");
    return;
  }

  if (strcmp(cmd, "Q") == 0)
  {
    snprintf(tx_msg, sizeof(tx_msg), "Q:%d,%d,%d\r\n", (int)g_app_state, (int)g_limit_state.x_pressed, (int)g_limit_state.y_pressed);
    Serial_SendHost(tx_msg);
    return;
  }

  Serial_SendHost("ER\r\n");
}

static void App_HandleCommand(const char *cmd)
{
  if ((strcmp(cmd, "PING") == 0) || (strcmp(cmd, "AT") == 0))
  {
    Serial_SendHost("PONG\r\n");
    return;
  }

  App_HandleBluetoothCommand(cmd);
}

static void App_TaskScheduler(void)
{
  App_TryEnableUart1();

#if APP_ENABLE_SERIAL_COMMAND
  if (g_uart1_ready != 0U)
  {
    Serial_Task();
  }
#endif
  LimitSwitch_Task();
  App_UpdateSafetyState();

#if APP_ENABLE_SERIAL_COMMAND
  if ((g_uart1_ready != 0U) && (Serial_GetCommand(g_cmd_buffer, sizeof(g_cmd_buffer)) != 0U))
  {
    App_HandleCommand(g_cmd_buffer);
  }
#endif
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  DWT_Delay_Init();
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  App_InitModules();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    App_TaskScheduler();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{
  uint32_t tim_clk_hz;

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  tim_clk_hz = HAL_RCC_GetPCLK2Freq();
  htim1.Init.Prescaler = (tim_clk_hz / 1000000U) - 1U;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 20000-1;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12|GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pins : PB12 PB13 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PA12 PA15 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
