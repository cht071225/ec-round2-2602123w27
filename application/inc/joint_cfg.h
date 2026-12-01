#ifndef JOINT_CFG_H
#define JOINT_CFG_H

#include "servo_map.h"

/* 四自由度机械臂：关节索引与标定表（任务书 T1/T3 要求参数集中在配置里） */

#define JOINT_NUM 4U

typedef enum {
    JOINT_BASE = 0,   /* 底座旋转 */
    JOINT_SHOULDER,   /* 肩关节 */
    JOINT_ELBOW,      /* 肘关节 */
    JOINT_GRIPPER     /* 夹爪开合 */
} joint_id_t;

/* 舵机脉宽的绝对上下限（SG90 标称 500~2500µs），任何情况下都不得越界 */
#define SERVO_PULSE_MIN_US 500U
#define SERVO_PULSE_MAX_US 2500U

/* 单个关节的完整标定参数 */
typedef struct {
    servo_axis_cfg_t map;        /* 角度 -> 脉宽 的线性映射，同时定义了软限位 */
    int16_t          deg10_home; /* 零位角度（上电回零目标），0.1° */
    int8_t           dir;        /* +1 = 角度增大时脉宽增大；-1 = 反向安装 */
} joint_cfg_t;

/* 标定表。上机后按实际机构修改本文件即可，算法代码不用动。 */
extern const joint_cfg_t g_joint_cfg[JOINT_NUM];

/* 把关节角按方向换算成映射用的角度（反向安装的关节取反） */
int16_t joint_cfg_apply_dir(uint8_t joint, int16_t deg10);

#endif /* JOINT_CFG_H */
