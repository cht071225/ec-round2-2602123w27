#include "bsp_led.h"

#include "main.h"

/* 1 = 低电平点亮（蓝板 PC13 的接法），0 = 高电平点亮 */
#define BSP_LED_ACTIVE_LOW 1U

static GPIO_PinState led_level_from_bool(bool on)
{
#if BSP_LED_ACTIVE_LOW
    return on ? GPIO_PIN_RESET : GPIO_PIN_SET;
#else
    return on ? GPIO_PIN_SET : GPIO_PIN_RESET;
#endif
}

void bsp_led_init(void)
{
    /* 引脚的方向和时钟已由 CubeMX 的 MX_GPIO_Init() 配好，
     * 这里只负责把 LED 置为熄灭状态，保证上电默认不亮。 */
    bsp_led_off();
}

void bsp_led_on(void)
{
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, led_level_from_bool(true));
}

void bsp_led_off(void)
{
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, led_level_from_bool(false));
}

void bsp_led_toggle(void)
{
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
}

bool bsp_led_is_on(void)
{
    GPIO_PinState level = HAL_GPIO_ReadPin(LED_GPIO_Port, LED_Pin);
#if BSP_LED_ACTIVE_LOW
    return (level == GPIO_PIN_RESET);
#else
    return (level == GPIO_PIN_SET);
#endif
}
