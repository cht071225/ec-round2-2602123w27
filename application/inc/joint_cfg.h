#ifndef JOINT_CFG_H
#define JOINT_CFG_H

#include "servo_map.h"

/* 四自由度机械臂：关节索引与配置表（任务书 T1/T3 要求参数集中在配置里） */

#define JOINT_NUM 4U

typedef enum {
    JOINT_BASE = 0,   /* 底座旋转 */
    JOINT_SHOULDER,   /* 肩关节 */
    JOINT_ELBOW,      /* 肘关节 */
    JOINT_GRIPPER     /* 夹爪开合 */
} joint_id_t;

/* 舵机脉宽的绝对上下限（SG90 标称 500~2500µs） */
#define SERVO_PULSE_MIN_US 500U
#define SERVO_PULSE_MAX_US 2500U

/* 各关节的机械行程与对应脉宽。上机后按实际标定结果修改这里即可。 */
extern const servo_axis_cfg_t g_joint_cfg[JOINT_NUM];

#endif /* JOINT_CFG_H */
