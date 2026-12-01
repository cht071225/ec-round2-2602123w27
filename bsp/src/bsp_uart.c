#include "bsp_uart.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "main.h"

/* CubeMX 在 main.c 中定义了该句柄 */
extern UART_HandleTypeDef huart1;

void bsp_uart_send(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0U) {
        return;
    }
    /* 阻塞发送：自检只在开机时打印一次，长度很短，占用几毫秒可以接受 */
    (void)HAL_UART_Transmit(&huart1, (uint8_t *)data, len, BSP_UART_TX_TIMEOUT_MS);
}

void bsp_uart_puts(const char *str)
{
    if (str == NULL) {
        return;
    }
    bsp_uart_send((const uint8_t *)str, (uint16_t)strlen(str));
}

void bsp_uart_printf(const char *fmt, ...)
{
    char    buf[128];
    va_list ap;
    int     n;

    va_start(ap, fmt);
    n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    if (n > 0) {
        if (n > (int)sizeof(buf) - 1) {
            n = (int)sizeof(buf) - 1;  /* 截断，防止越界 */
        }
        bsp_uart_send((const uint8_t *)buf, (uint16_t)n);
    }
}
