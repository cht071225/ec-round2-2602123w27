#ifndef BSP_KEY_H
#define BSP_KEY_H

#include <stdbool.h>

/* 板载按键（PA0）。
 * 默认按"按键接地"设计：内部上拉，按下读到低电平。
 * 若实际硬件是"按键接 3.3V"，把 BSP_KEY_ACTIVE_LOW 改成 0 即可。 */

void bsp_key_init(void);

/* 周期调用（建议 1ms 一次），内部完成消抖 */
void bsp_key_poll(void);

/* 返回"按下"事件：一次按下只返回一次 true，读完自动清零 */
bool bsp_key_pressed_event(void);

/* 当前是否处于按下状态（已消抖） */
bool bsp_key_is_down(void);

#endif /* BSP_KEY_H */
