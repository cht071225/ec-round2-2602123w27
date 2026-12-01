#include "bsp_usb_cdc.h"

#include <string.h>

#include "usbd_cdc_if.h"
#include "usbd_def.h"

/* CubeMX 在 usb_device.c 中定义，头文件未导出，这里自行声明 */
extern USBD_HandleTypeDef hUsbDeviceFS;

/* USB 协议栈发送时不复制数据，只保存指针，
 * 因此必须保证缓冲区在传输完成前一直有效 —— 用静态缓冲区最稳妥。 */
#define BSP_USB_CDC_TX_MAX 256U
static uint8_t s_tx_buf[BSP_USB_CDC_TX_MAX];

bool bsp_usb_cdc_is_ready(void)
{
    return (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED);
}

bool bsp_usb_cdc_send(const uint8_t *data, uint16_t len)
{
    if ((data == NULL) || (len == 0U) || (len > BSP_USB_CDC_TX_MAX)) {
        return false;
    }

    /* 主机还没把设备配置好，发出去也是丢，直接返回失败让上层重试 */
    if (!bsp_usb_cdc_is_ready()) {
        return false;
    }

    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if ((hcdc == NULL) || (hcdc->TxState != 0U)) {
        return false;   /* 上一包还在飞，等下一轮 */
    }

    memcpy(s_tx_buf, data, len);
    return (CDC_Transmit_FS(s_tx_buf, len) == USBD_OK);
}
