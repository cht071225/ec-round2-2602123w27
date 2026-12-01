#include "selfcheck.h"

#include <stdio.h>

#include "app_config.h"
#include "bsp_uart.h"
#include "main.h"

/* 复位原因在第一次读取时缓存下来：
 * 读完必须清除 RCC_CSR 的标志位，否则下次复位会误判；
 * 而自检信息可能被多次输出（串口 + USB），所以只读一次、缓存字符串。 */
static const char *s_cause = NULL;

/* 按 RCC_CSR 的复位标志判断本次复位原因。
 * 注意顺序：上电复位时 PORRST 与 PINRST 会同时置位，必须先判断 PORRST。 */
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

static const char *cause_cached(void)
{
    if (s_cause == NULL) {
        s_cause = reset_cause_to_string();
        __HAL_RCC_CLEAR_RESET_FLAGS();
    }
    return s_cause;
}

int selfcheck_format(char *out, size_t out_size)
{
    if ((out == NULL) || (out_size == 0U)) {
        return 0;
    }

    int n = snprintf(out, out_size,
                     "\r\n===== %s self-check =====\r\n"
                     "PROJECT : %s\r\n"
                     "SYSCLK  : %lu Hz (%lu.%02lu MHz)\r\n"
                     "RESET   : %s\r\n"
                     "VERSION : v%u.%u\r\n"
                     "BUILD   : %s %s\r\n"
                     "==========================\r\n",
                     APP_PROJECT_NAME,
                     APP_PROJECT_NAME,
                     (unsigned long)SystemCoreClock,
                     (unsigned long)(SystemCoreClock / 1000000UL),
                     (unsigned long)((SystemCoreClock / 10000UL) % 100UL),
                     cause_cached(),
                     (unsigned)APP_VERSION_MAJOR,
                     (unsigned)APP_VERSION_MINOR,
                     __DATE__, __TIME__);

    if (n < 0) {
        out[0] = '\0';
        return 0;
    }
    return n;
}

void selfcheck_run(void)
{
    char buf[256];
    (void)selfcheck_format(buf, sizeof(buf));
    bsp_uart_puts(buf);
}
