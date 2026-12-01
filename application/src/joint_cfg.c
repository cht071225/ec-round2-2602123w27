#include "joint_cfg.h"

/* 标定表：角度 0.1° 为单位，脉宽 µs 为单位。
 *
 * 初始值取 SG90 的典型值（500µs=0°，2500µs=180°）。
 * 实测时若发现某关节实际只到 170°，把该关节的 deg10_max 改成 1700 即可，
 * 不要去改 servo_map.c 里的算法 —— 这就是"参数不散落在代码中"的含义。 */
const servo_axis_cfg_t g_joint_cfg[JOINT_NUM] = {
    [JOINT_BASE] = {
        .deg10_min = 0,
        .deg10_max = 1800,
        .us_min    = SERVO_PULSE_MIN_US,
        .us_max    = SERVO_PULSE_MAX_US,
    },
    [JOINT_SHOULDER] = {
        .deg10_min = 0,
        .deg10_max = 1800,
        .us_min    = SERVO_PULSE_MIN_US,
        .us_max    = SERVO_PULSE_MAX_US,
    },
    [JOINT_ELBOW] = {
        .deg10_min = 0,
        .deg10_max = 1800,
        .us_min    = SERVO_PULSE_MIN_US,
        .us_max    = SERVO_PULSE_MAX_US,
    },
    [JOINT_GRIPPER] = {
        .deg10_min = 0,
        .deg10_max = 1800,
        .us_min    = SERVO_PULSE_MIN_US,
        .us_max    = SERVO_PULSE_MAX_US,
    },
};
