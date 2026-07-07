#include "serial.h"
#include <string.h>

static Serial_Context_t g_serial_ctx;
static char g_rx_line[BSP_SERIAL_RX_BUFFER_SIZE];
static uint16_t g_rx_index = 0U;
static uint8_t g_cmd_ready = 0U;
static uint32_t g_last_rx_tick = 0U;
static UART_HandleTypeDef *g_last_rx_uart = NULL;
static uint8_t g_rx_byte_host = 0U;

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uint8_t ch = 0U;
    if ((huart == g_serial_ctx.uart_host) && (g_serial_ctx.uart_host != NULL))
    {
        ch = g_rx_byte_host;
        g_last_rx_uart = g_serial_ctx.uart_host;
        HAL_UART_Receive_IT(g_serial_ctx.uart_host, &g_rx_byte_host, 1U);
    }
    else
    {
        return;
    }

    g_last_rx_tick = HAL_GetTick();

    if ((ch == '\r') || (ch == '\n'))
    {
        if (g_rx_index > 0U)
        {
            g_rx_line[g_rx_index] = '\0';
            g_cmd_ready = 1U;
            g_rx_index = 0U;
        }
        return;
    }

    if (g_cmd_ready != 0U)
    {
        return;
    }

    if (g_rx_index < (BSP_SERIAL_RX_BUFFER_SIZE - 1U))
    {
        g_rx_line[g_rx_index++] = (char)ch;
    }
    else
    {
        g_rx_index = 0U;
    }
}

static uint16_t Serial_SafeStrLen(const char *str, uint16_t max_len)
{
    uint16_t len = 0U;
    if (str == NULL)
    {
        return 0U;
    }

    while ((len < max_len) && (str[len] != '\0'))
    {
        len++;
    }

    return len;
}

void Serial_Init(UART_HandleTypeDef *uart_host, UART_HandleTypeDef *uart_motor)
{
    g_serial_ctx.uart_host = uart_host;
    g_serial_ctx.uart_motor = uart_motor;
    g_rx_index = 0U;
    g_cmd_ready = 0U;
    g_last_rx_tick = HAL_GetTick();
    g_last_rx_uart = uart_host;
    memset(g_rx_line, 0, sizeof(g_rx_line));
    if (g_serial_ctx.uart_host != NULL)
    {
        HAL_UART_Receive_IT(g_serial_ctx.uart_host, &g_rx_byte_host, 1U);
    }
}

void Serial_Task(void)
{
    uint32_t now_tick = HAL_GetTick();
    if ((g_cmd_ready == 0U) &&
        (g_rx_index > 0U) &&
        ((now_tick - g_last_rx_tick) >= BSP_SERIAL_IDLE_TIMEOUT_MS))
    {
        g_rx_line[g_rx_index] = '\0';
        g_cmd_ready = 1U;
        g_rx_index = 0U;
    }
}

uint8_t Serial_GetCommand(char *out_cmd, uint16_t max_len)
{
    uint16_t copy_len = 0U;

    if ((g_cmd_ready == 0U) || (out_cmd == NULL) || (max_len == 0U))
    {
        return 0U;
    }

    copy_len = Serial_SafeStrLen(g_rx_line, (uint16_t)sizeof(g_rx_line));
    if (copy_len >= max_len)
    {
        copy_len = (uint16_t)(max_len - 1U);
    }

    memcpy(out_cmd, g_rx_line, copy_len);
    out_cmd[copy_len] = '\0';
    g_cmd_ready = 0U;
    memset(g_rx_line, 0, sizeof(g_rx_line));
    return 1U;
}

HAL_StatusTypeDef Serial_SendHost(const char *text)
{
    HAL_StatusTypeDef ret = HAL_ERROR;
    uint16_t len = 0U;
    if ((text == NULL) || (g_serial_ctx.uart_host == NULL))
    {
        return HAL_ERROR;
    }

    len = Serial_SafeStrLen(text, BSP_SERIAL_RX_BUFFER_SIZE);

    if (g_last_rx_uart != NULL)
    {
        ret = HAL_UART_Transmit(g_last_rx_uart, (uint8_t *)text, len, BSP_SERIAL_TX_TIMEOUT_MS);
    }
    else
    {
        ret = HAL_UART_Transmit(g_serial_ctx.uart_host, (uint8_t *)text, len, BSP_SERIAL_TX_TIMEOUT_MS);
    }

#if BSP_SERIAL_ENABLE_ECHO
    if ((g_serial_ctx.uart_host != NULL) && (g_serial_ctx.uart_host != g_last_rx_uart))
    {
        HAL_UART_Transmit(g_serial_ctx.uart_host, (uint8_t *)text, len, BSP_SERIAL_TX_TIMEOUT_MS);
    }
#endif
    return ret;
}
