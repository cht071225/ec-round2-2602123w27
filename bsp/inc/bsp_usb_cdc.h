#ifndef BSP_USB_CDC_H
#define BSP_USB_CDC_H

#include <stdbool.h>
#include <stdint.h>

/* USB 虚拟串口（CDC 类）发送封装。
 * 外设与协议栈由 CubeMX 生成的 MX_USB_DEVICE_Init() 初始化，
 * 本模块只负责"判断是否可以发"和"把数据发出去"。 */

/* USB 是否已完成枚举（主机已配置设备） */
bool bsp_usb_cdc_is_ready(void);

/* 发送一段数据。
 * 返回 true 表示已成功交给 USB 协议栈；
 * 返回 false 表示未枚举完成，或上一次发送还没完成（调用方稍后重试）。 */
bool bsp_usb_cdc_send(const uint8_t *data, uint16_t len);

#endif /* BSP_USB_CDC_H */
