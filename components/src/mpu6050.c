#include "mpu6050.h"

/* 寄存器地址（MPU6050 数据手册） */
#define REG_SMPLRT_DIV   0x19U
#define REG_CONFIG       0x1AU
#define REG_GYRO_CONFIG  0x1BU
#define REG_ACCEL_CONFIG 0x1CU
#define REG_ACCEL_XOUT_H 0x3BU
#define REG_PWR_MGMT_1   0x6BU
#define REG_WHO_AM_I     0x75U

#define MPU6050_TIMEOUT_MS 20U   /* 单次 I²C 超时，防止总线异常时卡死主循环 */

static I2C_HandleTypeDef *s_i2c = NULL;

static bool write_reg(uint8_t reg, uint8_t val)
{
    if (s_i2c == NULL) {
        return false;
    }
    return (HAL_I2C_Mem_Write(s_i2c, MPU6050_I2C_ADDR, reg,
                              I2C_MEMADD_SIZE_8BIT, &val, 1U,
                              MPU6050_TIMEOUT_MS) == HAL_OK);
}

bool mpu6050_who_am_i(uint8_t *id)
{
    if ((s_i2c == NULL) || (id == NULL)) {
        return false;
    }
    return (HAL_I2C_Mem_Read(s_i2c, MPU6050_I2C_ADDR, REG_WHO_AM_I,
                             I2C_MEMADD_SIZE_8BIT, id, 1U,
                             MPU6050_TIMEOUT_MS) == HAL_OK);
}

bool mpu6050_init(I2C_HandleTypeDef *hi2c)
{
    uint8_t id = 0U;

    if (hi2c == NULL) {
        return false;
    }
    s_i2c = hi2c;

    /* 先读 ID，确认器件在线（不在线直接返回，避免后面一堆超时） */
    if (!mpu6050_who_am_i(&id) || (id != 0x68U)) {
        return false;
    }

    /* 唤醒：PWR_MGMT_1 的 SLEEP 位清零，时钟源用内部 8MHz 振荡 */
    (void)write_reg(REG_PWR_MGMT_1, 0x01U);
    HAL_Delay(50);   /* 数据手册要求唤醒后等待稳定 */

    (void)write_reg(REG_SMPLRT_DIV, 0x04U);      /* 采样率 1kHz/(1+4) = 200Hz */
    (void)write_reg(REG_CONFIG, 0x03U);          /* DLPF 44Hz，抑制高频噪声 */
    (void)write_reg(REG_GYRO_CONFIG, 0x00U);     /* ±250°/s */
    (void)write_reg(REG_ACCEL_CONFIG, 0x00U);    /* ±2g */

    return true;
}

bool mpu6050_read_raw(mpu6050_raw_t *out)
{
    uint8_t buf[14];

    if ((s_i2c == NULL) || (out == NULL)) {
        return false;
    }

    /* 0x3B 起连续 14 字节：ax,ay,az,temp,gx,gy,gz（高字节在前） */
    if (HAL_I2C_Mem_Read(s_i2c, MPU6050_I2C_ADDR, REG_ACCEL_XOUT_H,
                         I2C_MEMADD_SIZE_8BIT, buf, sizeof(buf),
                         MPU6050_TIMEOUT_MS) != HAL_OK) {
        return false;
    }

    out->acc[0]   = (int16_t)((buf[0]  << 8) | buf[1]);
    out->acc[1]   = (int16_t)((buf[2]  << 8) | buf[3]);
    out->acc[2]   = (int16_t)((buf[4]  << 8) | buf[5]);
    out->temp_raw = (int16_t)((buf[6]  << 8) | buf[7]);
    out->gyro[0]  = (int16_t)((buf[8]  << 8) | buf[9]);
    out->gyro[1]  = (int16_t)((buf[10] << 8) | buf[11]);
    out->gyro[2]  = (int16_t)((buf[12] << 8) | buf[13]);

    return true;
}
