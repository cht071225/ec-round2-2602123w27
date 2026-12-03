#include "joint_cfg.h"

/* 标定表：角度 0.1° 为单位，脉宽 µs 为单位。
 *
 * 说明：
 *  - map.deg10_min / deg10_max 同时作为该关节的**软限位**
 *  - deg10_home 是上电回零的目标，取行程中点比较安全
 *  - dir = -1 用于反向安装的舵机（角度增大但舵机要反转）
 *
 * 实测时如果某关节只能转到 170°，把该关节的 deg10_max 改成 1700 即可。 */
const joint_cfg_t g_joint_cfg[JOINT_NUM] = {
    [JOINT_BASE] = {
        /* 底座：2026-12-02 装机后实测，15°~165° 全程顺畅、两端无顶住，
         * 故把软限位定在此范围（而不是理论上的 0~180°）。 */
        .map = {
            .deg10_min = 150,
            .deg10_max = 1650,
            .us_min    = 650,    /* 15.0° 对应脉宽 */
            .us_max    = 2150,   /* 165.0° 对应脉宽 */
        },
        .deg10_home = 900,   /* 90°，行程中点 */
        .dir        = 1,
    },
    [JOINT_SHOULDER] = {
        .map = {
            .deg10_min = 0,
            .deg10_max = 1800,
            .us_min    = SERVO_PULSE_MIN_US,
            .us_max    = SERVO_PULSE_MAX_US,
        },
        .deg10_home = 900,
        .dir        = 1,
    },
    [JOINT_ELBOW] = {
        .map = {
            .deg10_min = 0,
            .deg10_max = 1800,
            .us_min    = SERVO_PULSE_MIN_US,
            .us_max    = SERVO_PULSE_MAX_US,
        },
        .deg10_home = 900,
        .dir        = 1,
    },
    [JOINT_GRIPPER] = {
        .map = {
            .deg10_min = 0,
            .deg10_max = 1800,
            .us_min    = SERVO_PULSE_MIN_US,
            .us_max    = SERVO_PULSE_MAX_US,
        },
        .deg10_home = 900,
        .dir        = 1,
    },
};

int16_t joint_cfg_apply_dir(uint8_t joint, int16_t deg10)
{
    if (joint >= JOINT_NUM) {
        return deg10;
    }
    if (g_joint_cfg[joint].dir < 0) {
        /* 反向安装：把角度翻转，使"角度增大"对应"脉宽减小" */
        const servo_axis_cfg_t *m = &g_joint_cfg[joint].map;
        return (int16_t)(m->deg10_min + m->deg10_max - deg10);
    }
    return deg10;
}
