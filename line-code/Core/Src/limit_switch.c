#include "limit_switch.h"

typedef struct
{
    uint8_t stable_state;
    uint8_t last_raw_state;
    uint8_t debounce_count;
} LimitSwitch_Filter_t;

static LimitSwitch_Filter_t g_x_filter;
static LimitSwitch_Filter_t g_y_filter;
static uint32_t g_last_sample_tick = 0U;

static uint8_t LimitSwitch_ReadRaw(GPIO_TypeDef *port, uint16_t pin)
{
    GPIO_PinState pin_state = HAL_GPIO_ReadPin(port, pin);
    return (pin_state == BSP_LIMIT_ACTIVE_LEVEL) ? 1U : 0U;
}

static void LimitSwitch_FilterUpdate(LimitSwitch_Filter_t *filter, uint8_t raw_state)
{
    if (raw_state != filter->last_raw_state)
    {
        filter->last_raw_state = raw_state;
        filter->debounce_count = 0U;
        return;
    }

    if (filter->debounce_count < BSP_LIMIT_DEBOUNCE_TICKS)
    {
        filter->debounce_count++;
    }

    if (filter->debounce_count >= BSP_LIMIT_DEBOUNCE_TICKS)
    {
        filter->stable_state = raw_state;
    }
}

void LimitSwitch_Init(void)
{
    g_x_filter.stable_state = 0U;
    g_x_filter.last_raw_state = 0U;
    g_x_filter.debounce_count = 0U;

    g_y_filter.stable_state = 0U;
    g_y_filter.last_raw_state = 0U;
    g_y_filter.debounce_count = 0U;

    g_last_sample_tick = HAL_GetTick();
}

void LimitSwitch_Task(void)
{
    uint32_t now = HAL_GetTick();
    if ((now - g_last_sample_tick) < BSP_LIMIT_SAMPLE_PERIOD_MS)
    {
        return;
    }

    g_last_sample_tick = now;
    LimitSwitch_FilterUpdate(&g_x_filter, LimitSwitch_ReadRaw(BSP_LIMIT_X_GPIO_PORT, BSP_LIMIT_X_GPIO_PIN));
    LimitSwitch_FilterUpdate(&g_y_filter, LimitSwitch_ReadRaw(BSP_LIMIT_Y_GPIO_PORT, BSP_LIMIT_Y_GPIO_PIN));
}

LimitSwitch_State_t LimitSwitch_GetState(void)
{
    LimitSwitch_State_t state;
    state.x_pressed = g_x_filter.stable_state;
    state.y_pressed = g_y_filter.stable_state;
    return state;
}
