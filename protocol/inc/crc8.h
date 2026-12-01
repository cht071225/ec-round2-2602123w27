#ifndef CRC8_H
#define CRC8_H

#include <stdint.h>

/* CRC8：多项式 0x07，初值 0x00，不反射，输出不异或
 * 参数与任务书《附件一 通讯协议 V1.0》第 7 节完全一致 */
uint8_t crc8(const uint8_t *buf, uint32_t len);

#endif /* CRC8_H */
