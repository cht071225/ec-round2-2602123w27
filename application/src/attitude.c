#include "attitude.h"

#include <math.h>

#include "main.h"
#include "mpu6050.h"

extern I2C_HandleTypeDef hi2c1;

#define RAD_TO_DEG 57.29578f

static float    s_pitch;            /* 当前俯仰角（度） */
static float    s_pitch_offset;     /* 校准得到的水平偏移，使静止时读 0 */
static float    s_gyro_bias[3];     /* 陀螺仪零偏（LSB） */

static bool     s_calibrated;
static bool     s_fault;
static bool     s_absent;           /* 上电时就没检测到传感器（未接/损坏） */
static uint16_t s_fail_count;       /* 连续失败次数 */
static uint16_t s_ok_count;         /* 连续成功次数 */
static uint16_t s_total_errors;     /* 累计错误数（调试用） */

/* 用加速度算倾角：静止时重力分量决定倾斜角度 */
static float accel_pitch_deg(const mpu6050_raw_t *raw)
{
    const float ax = (float)raw->acc[0] / MPU6050_ACCEL_LSB_PER_G;
    const float ay = (float)raw->acc[1] / MPU6050_ACCEL_LSB_PER_G;
    const float az = (float)raw->acc[2] / MPU6050_ACCEL_LSB_PER_G;

    /* 俯仰角：绕 Y 轴倾斜。atan2 比 atan 更稳（不会在 ±90° 附近发散） */
    return atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
}

bool attitude_init(void)
{
    mpu6050_raw_t raw;
    float gyro_sum[3] = { 0.0f, 0.0f, 0.0f };
    float pitch_sum   = 0.0f;
    uint16_t got      = 0U;

    s_calibrated   = false;
    s_fault        = false;
    s_absent       = false;
    s_fail_count   = 0U;
    s_ok_count     = 0U;
    s_total_errors = 0U;
    s_pitch        = 0.0f;
    s_pitch_offset = 0.0f;

    if (!mpu6050_init(&hi2c1)) {
        /* 上电就没有传感器：标记为"缺失"，不进入故障态。
         * 运行中失联才按任务书要求 1 秒内进安全态。 */
        s_absent = true;
        return false;
    }

    /* 静止校准：采若干次求平均。
     * 这一步必须在机械臂静止时执行，否则零偏会被运动污染。 */
    for (uint16_t i = 0U; i < ATTITUDE_CALIB_SAMPLES; ++i) {
        if (mpu6050_read_raw(&raw)) {
            gyro_sum[0] += (float)raw.gyro[0];
            gyro_sum[1] += (float)raw.gyro[1];
            gyro_sum[2] += (float)raw.gyro[2];
            pitch_sum   += accel_pitch_deg(&raw);
            got++;
        }
        HAL_Delay(5);
    }

    if (got < (ATTITUDE_CALIB_SAMPLES / 2U)) {
        s_fault = true;   /* 采样太少，说明通信不稳定 */
        return false;
    }

    for (uint8_t k = 0U; k < 3U; ++k) {
        s_gyro_bias[k] = gyro_sum[k] / (float)got;
    }
    s_pitch_offset = pitch_sum / (float)got;   /* 让静止时读数为 0 */
    s_pitch        = 0.0f;
    s_calibrated   = true;

    return true;
}

bool attitude_update(void)
{
    mpu6050_raw_t raw;

    /* 上电时就没接传感器：持续尝试重新初始化，不再计入故障 */
    if (s_absent) {
        if (mpu6050_init(&hi2c1)) {
            s_absent     = false;      /* 接上了：从下一拍开始正常读数 */
            s_fail_count = 0U;
        }
        return false;
    }

    if (!mpu6050_read_raw(&raw)) {
        s_fail_count++;
        s_ok_count = 0U;
        s_total_errors++;

        /* 连续失败累计到 1 秒 -> 置故障 */
        if (s_fail_count >= ATTITUDE_FAULT_TICKS) {
            s_fault = true;
        }
        return false;
    }

    s_fail_count = 0U;
    s_ok_count++;

    /* 故障后重新接好：连续成功若干次自动恢复 */
    if (s_fault && (s_ok_count >= ATTITUDE_RECOVER_TICKS)) {
        s_fault = false;
    }

    if (s_calibrated) {
        /* 陀螺仪 Y 轴角速度（扣掉零偏），单位 °/s */
        const float gyro_y = ((float)raw.gyro[1] - s_gyro_bias[1]) / MPU6050_GYRO_LSB_PER_DPS;
        const float acc_p  = accel_pitch_deg(&raw) - s_pitch_offset;

        /* 互补滤波：陀螺积分为主（短期稳），加速度修正（长期不漂） */
        const float dt = (float)ATTITUDE_TICK_MS / 1000.0f;
        s_pitch = 0.98f * (s_pitch + gyro_y * dt) + 0.02f * acc_p;
    }

    return true;
}

int16_t attitude_get_pitch_deg10(void)
{
    float v = s_pitch * 10.0f;
    return (int16_t)((v >= 0.0f) ? (v + 0.5f) : (v - 0.5f));
}

bool attitude_is_fault(void)
{
    return s_fault;
}

bool attitude_is_absent(void)
{
    return s_absent;
}

bool attitude_is_calibrated(void)
{
    return s_calibrated;
}

uint16_t attitude_get_error_count(void)
{
    return s_total_errors;
}
