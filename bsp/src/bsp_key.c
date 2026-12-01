#include "bsp_key.h"

#include "main.h"

#define BSP_KEY_ACTIVE_LOW 1U  /* 1 = 按下为低电平；0 = 按下为高电平 */
#define BSP_KEY_DEBOUNCE_MS 20U

static bool     s_is_down;          /* 消抖后的稳定状态 */
static bool     s_raw_last;         /* 上一次采样到的原始状态 */
static uint32_t s_raw_change_tick;  /* 原始状态最近一次变化的时刻 */
static bool     s_press_event;      /* 待消费的"按下"事件 */

static bool key_read_raw(void)
{
    GPIO_PinState level = HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin);
    bool is_high = (level == GPIO_PIN_SET);
#if BSP_KEY_ACTIVE_LOW
    return !is_high;
#else
    return is_high;
#endif
}

void bsp_key_init(void)
{
    GPIO_InitTypeDef init = {0};

    /* CubeMX 里 PA0 配的是 NOPULL，这里按实际硬件补上内部上下拉 */
    init.Pin  = KEY_Pin;
    init.Mode = GPIO_MODE_INPUT;
#if BSP_KEY_ACTIVE_LOW
    init.Pull = GPIO_PULLUP;
#else
    init.Pull = GPIO_PULLDOWN;
#endif
    HAL_GPIO_Init(KEY_GPIO_Port, &init);

    s_is_down        = false;
    s_raw_last       = key_read_raw();
    s_raw_change_tick = HAL_GetTick();
    s_press_event    = false;
}

void bsp_key_poll(void)
{
    bool     raw = key_read_raw();
    uint32_t now = HAL_GetTick();

    if (raw != s_raw_last) {
        /* 原始电平变了，重新开始计时（抖动的过程不走 else 分支） */
        s_raw_last        = raw;
        s_raw_change_tick = now;
        return;
    }

    /* 原始电平稳定超过消抖时间，才认为状态真的改变 */
    if (raw != s_is_down && (now - s_raw_change_tick) >= BSP_KEY_DEBOUNCE_MS) {
        s_is_down = raw;
        if (s_is_down) {
            s_press_event = true;
        }
    }
}

bool bsp_key_pressed_event(void)
{
    if (!s_press_event) {
        return false;
    }
    s_press_event = false;
    return true;
}

bool bsp_key_is_down(void)
{
    return s_is_down;
}
