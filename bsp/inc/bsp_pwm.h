#ifndef BSP_PWM_H
#define BSP_PWM_H

#include <stdint.h>

/* 四路舵机 PWM（TIM3 CH1~CH4 -> PA6 / PA7 / PB0 / PB1）
 *
 * 时基已由 CubeMX 配好：PSC=71（1 count = 1µs）、ARR=19999（周期 20ms = 50Hz）。
 * 因此写入的比较值直接等于脉宽的微秒数，不需要换算。 */

#define BSP_PWM_CH_NUM 4U

/* 启动四路 PWM，并把脉宽置为中位 1500µs */
void bsp_pwm_init(void);

/* 设置某一路脉宽（µs）。ch = 0~3 对应 CH1~CH4，超出 500~2500 会被钳位。 */
void bsp_pwm_set_us(uint8_t ch, uint16_t us);

/* 读取某一路当前脉宽（µs） */
uint16_t bsp_pwm_get_us(uint8_t ch);

#endif /* BSP_PWM_H */
