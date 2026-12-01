#include "bsp_pwm.h"

#include "joint_cfg.h"
#include "main.h"

/* CubeMX 在 main.c 中定义 */
extern TIM_HandleTypeDef htim3;

/* 通道索引 -> HAL 通道号 */
static const uint32_t s_hal_ch[BSP_PWM_CH_NUM] = {
    TIM_CHANNEL_1,
    TIM_CHANNEL_2,
    TIM_CHANNEL_3,
    TIM_CHANNEL_4,
};

/* 缓存每路当前脉宽，避免重复读寄存器 */
static uint16_t s_us_cache[BSP_PWM_CH_NUM];

void bsp_pwm_init(void)
{
    for (uint8_t i = 0U; i < BSP_PWM_CH_NUM; ++i) {
        /* 先把比较值设成中位再启动，避免上电瞬间输出 0µs 导致舵机乱抖 */
        bsp_pwm_set_us(i, 1500U);
        (void)HAL_TIM_PWM_Start(&htim3, s_hal_ch[i]);
    }
}

void bsp_pwm_set_us(uint8_t ch, uint16_t us)
{
    if (ch >= BSP_PWM_CH_NUM) {
        return;
    }

    /* 硬件层再钳一次：即使上层算错，也绝不输出超出舵机行程的脉宽（T3 要求） */
    if (us < SERVO_PULSE_MIN_US) {
        us = SERVO_PULSE_MIN_US;
    } else if (us > SERVO_PULSE_MAX_US) {
        us = SERVO_PULSE_MAX_US;
    }

    s_us_cache[ch] = us;

    /* 计数器已是 1MHz，比较值 = 微秒数 */
    __HAL_TIM_SET_COMPARE(&htim3, s_hal_ch[ch], us);
}

uint16_t bsp_pwm_get_us(uint8_t ch)
{
    if (ch >= BSP_PWM_CH_NUM) {
        return 0U;
    }
    return s_us_cache[ch];
}
