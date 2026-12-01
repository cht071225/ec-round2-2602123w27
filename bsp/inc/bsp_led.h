#ifndef BSP_LED_H
#define BSP_LED_H

#include <stdbool.h>

/* 板载 LED（PC13）。
 * 蓝板的 LED 接法是：引脚 -> 限流电阻 -> LED -> 3.3V，
 * 因此引脚输出低电平时 LED 点亮，输出高电平时熄灭。 */
void bsp_led_init(void);
void bsp_led_on(void);
void bsp_led_off(void);
void bsp_led_toggle(void);
bool bsp_led_is_on(void);

#endif /* BSP_LED_H */
