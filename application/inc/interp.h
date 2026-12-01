#ifndef INTERP_H
#define INTERP_H

#include <stdbool.h>
#include <stdint.h>

#include "joint_cfg.h"

/* 多轴插补（任务书 T2）
 *
 * 核心思想：四轴共用一条归一化时间曲线 s(t) ∈ [0,1]
 *      θⱼ(t) = θⱼ_start + Δθⱼ · s(t)
 * 这样 s 从 0 到 1 的过程中，四轴必然"同时出发、同时到位"。
 *
 * s(t) 的形状由速度规划决定，保证速度和加速度连续，不会出现阶跃。 */

typedef enum {
    INTERP_PROFILE_STEP      = 0,  /* 阶跃：直接到目标 */
    INTERP_PROFILE_TRAPEZOID = 1,  /* 梯形速度：加速-匀速-减速 */
    INTERP_PROFILE_SCURVE    = 2,  /* S 曲线：五次多项式，加速度也连续 */
} interp_profile_t;

/* 复位内部状态 */
void interp_init(void);

/* 启动一次多轴插补。
 *   target[]     : 四个关节的目标角（0.1°）
 *   duration_ms  : 期望运动时间；实际时间会被速度/加速度上限拉长
 *   profile      : 速度曲线形状
 * 返回 true 表示已接受。 */
bool interp_start(const int16_t target[JOINT_NUM], uint16_t duration_ms, uint8_t profile);

/* 200Hz 调用一次（每 5ms） */
void interp_tick_5ms(void);

/* 是否还在运动 */
bool interp_is_busy(void);

/* 当前插补输出的关节角（0.1°） */
int16_t interp_get_pos(uint8_t joint);

/* 本次运动实际用时（ms），运动结束后有效 */
uint32_t interp_get_last_duration_ms(void);

#endif /* INTERP_H */
