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
        /* 底座：齿轮/连杆减速传动，舵机轴只需小角度即可驱动机构全行程。
         * 实测 ±20° 有卡顿、±10° 顺畅，故取 ±10° 作为软限位，
         * 比机构真实极限留有余量，避免装配公差或温漂导致撞死。 */
        .map = {
            .deg10_min = 800,    /* 80.0° */
            .deg10_max = 1000,   /* 100.0° */
            .us_min    = 950,    /* 80.0° 对应脉宽 */
            .us_max    = 1150,   /* 100.0° 对应脉宽 */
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
