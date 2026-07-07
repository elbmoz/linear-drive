#ifndef SERIAL_H
#define SERIAL_H

#include "stm32f1xx_hal.h"
#include "bsp_config.h"

typedef struct
{
    UART_HandleTypeDef *uart_host;
    UART_HandleTypeDef *uart_motor;
} Serial_Context_t;

void Serial_Init(UART_HandleTypeDef *uart_host, UART_HandleTypeDef *uart_motor);
void Serial_Task(void);
uint8_t Serial_GetCommand(char *out_cmd, uint16_t max_len);
HAL_StatusTypeDef Serial_SendHost(const char *text);

#endif
