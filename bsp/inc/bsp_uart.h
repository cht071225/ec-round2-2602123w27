#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>

/* 调试串口 USART1（PA9 = TX, PA10 = RX），115200 8N1。
 * 外设本身由 CubeMX 的 MX_USART1_UART_Init() 初始化，
 * 这里只提供发送封装，供自检信息打印使用。 */

#define BSP_UART_TX_TIMEOUT_MS 200U

void bsp_uart_send(const uint8_t *data, uint16_t len);
void bsp_uart_puts(const char *str);
void bsp_uart_printf(const char *fmt, ...);

#endif /* BSP_UART_H */
