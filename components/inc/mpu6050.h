#ifndef MPU6050_H
#define MPU6050_H

#include <stdbool.h>
#include <stdint.h>

#include "main.h"

/* MPU6050 六轴传感器驱动（硬件 I²C，400kHz）
 *
 * 量程固定为：加速度 ±2g（16384 LSB/g），角速度 ±250°/s（131 LSB/(°/s)）。
 * 所有函数返回 bool：false 表示 I²C 通信失败（NAK、超时或断线）。 */

#define MPU6050_I2C_ADDR        (0x68U << 1)   /* AD0 接地时的 7 位地址 */
#define MPU6050_ACCEL_LSB_PER_G 16384.0f
#define MPU6050_GYRO_LSB_PER_DPS 131.0f

typedef struct {
    int16_t acc[3];    /* ax, ay, az，原始值 */
    int16_t gyro[3];   /* gx, gy, gz，原始值 */
    int16_t temp_raw;  /* 温度原始值 */
} mpu6050_raw_t;

/* 初始化：唤醒、设量程、读 WHO_AM_I 校验。返回 false 表示器件不在线。 */
bool mpu6050_init(I2C_HandleTypeDef *hi2c);

/* 读一次原始数据。返回 false 表示 I²C 失败。 */
bool mpu6050_read_raw(mpu6050_raw_t *out);

/* 读 WHO_AM_I（正常应为 0x68），用于自检 */
bool mpu6050_who_am_i(uint8_t *id);

#endif /* MPU6050_H */
