#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* 全局配置集中在此处，避免参数散落在业务代码里（任务书 T1 要求） */

#define APP_PROJECT_NAME   "ec-round2"
#define APP_VERSION_MAJOR  1U
#define APP_VERSION_MINOR  0U

/* 系统时钟：HSE 8MHz x PLL9 = 72MHz */
#define APP_SYSCLK_HZ      72000000UL

/* 调试串口 */
#define APP_UART_BAUDRATE  115200UL

/* 板载 LED 闪烁周期：亮 500ms + 灭 500ms = 1Hz */
#define APP_LED_HALF_PERIOD_MS  500U

#endif /* APP_CONFIG_H */
