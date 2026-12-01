#include "crc8.h"

#include <stddef.h>

uint8_t crc8(const uint8_t *buf, uint32_t len)
{
    uint8_t crc = 0x00U;

    if (buf == NULL) {
        return crc;
    }

    while (len-- > 0U) {
        crc ^= *buf++;
        for (int i = 0; i < 8; ++i) {
            /* 最高位为 1 则左移后异或多项式，否则只左移 */
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x07U) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}
