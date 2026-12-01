#include "selfcheck.h"

#include "app_config.h"
#include "bsp_uart.h"
#include "main.h"

/* 按 RCC_CSR 的复位标志判断本次复位的原因。
 *
 * 注意顺序：上电复位时 PORRST 与 PINRST 会同时置位，
 * 因此必须先判断 PORRST，否则永远只会报 PIN。
 */
static const char *reset_cause_to_string(void)
{
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST)  != 0U) { return "POR   (power-on reset)"; }
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST)  != 0U) { return "PIN   (NRST pin reset)"; }
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST)  != 0U) { return "SW    (software reset)"; }
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != 0U) { return "IWDG  (independent watchdog)"; }
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST) != 0U) { return "WWDG  (window watchdog)"; }
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST) != 0U) { return "LPWR  (low-power reset)"; }
    return "UNKNOWN";
}

void selfcheck_run(void)
{
    const char *cause = reset_cause_to_string();

    /* 读完之后清除标志，这样下次复位时能重新判断 */
    __HAL_RCC_CLEAR_RESET_FLAGS();

    bsp_uart_printf("\r\n\r\n");
    bsp_uart_printf("===== %s self-check =====\r\n", APP_PROJECT_NAME);
    bsp_uart_printf("PROJECT : %s\r\n", APP_PROJECT_NAME);
    bsp_uart_printf("SYSCLK  : %lu Hz (%lu.%02lu MHz)\r\n",
                    (unsigned long)SystemCoreClock,
                    (unsigned long)(SystemCoreClock / 1000000UL),
                    (unsigned long)((SystemCoreClock / 10000UL) % 100UL));
    bsp_uart_printf("RESET   : %s\r\n", cause);
    bsp_uart_printf("VERSION : v%u.%u\r\n",
                    (unsigned)APP_VERSION_MAJOR, (unsigned)APP_VERSION_MINOR);
    bsp_uart_printf("BUILD   : %s %s\r\n", __DATE__, __TIME__);
    bsp_uart_printf("==========================\r\n");
}
