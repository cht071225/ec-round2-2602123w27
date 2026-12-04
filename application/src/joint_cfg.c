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
        /* 底座：齿轮/连杆减速传动。实测 ±20° 卡顿、±10° 顺畅，
         * 故软限位取 ±10°（80~100°），对应 950~1150µs。 */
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
        /* 肩：SG90 带整条手臂，扭矩不足（托住才顺），软限位收到 ±5° 保守值，
         * 避免姿态指令把机构顶死。后续换 MG996R 后再放开。 */
        .map = {
            .deg10_min = 850,
            .deg10_max = 950,
            .us_min    = 1000,
            .us_max    = 1100,
        },
        .deg10_home = 900,
        .dir        = 1,
    },
    [JOINT_ELBOW] = {
        /* 肘：零位需重装摆臂对齐后重新标定，先按 ±5° 保守值运行 */
        .map = {
            .deg10_min = 850,
            .deg10_max = 950,
            .us_min    = 1000,
            .us_max    = 1100,
        },
        .deg10_home = 900,
        .dir        = 1,
    },
    [JOINT_GRIPPER] = {
        /* 夹爪：空载顺畅，先给 ±20°，实测后再调整 */
        .map = {
            .deg10_min = 700,
            .deg10_max = 1100,
            .us_min    = 900,
            .us_max    = 1300,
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
