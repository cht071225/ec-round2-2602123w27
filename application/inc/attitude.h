#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>

/* 姿态解算与传感器故障管理（任务书 T4）
 *
 * - 上电静止校准：记录陀螺仪零偏与加速度的水平偏移
 * - 互补滤波：加速度（长期准）+ 陀螺仪（短期稳）
 * - 连续读失败累计达 1 秒 -> 置故障，停运动；恢复后自动解除 */

#define ATTITUDE_TICK_MS        20U    /* 50Hz 姿态更新 */
#define ATTITUDE_FAULT_TICKS    50U    /* 50 × 20ms = 1s 判定为故障 */
#define ATTITUDE_RECOVER_TICKS  10U    /* 连续 10 次成功则解除故障 */
#define ATTITUDE_CALIB_SAMPLES  100U   /* 校准采样次数 */

/* 初始化（含一次静止校准）。返回 false 表示模块不在线。 */
bool attitude_init(void);

/* 周期调用（20ms），返回本次读取是否成功 */
bool attitude_update(void);

/* 当前实测俯仰角，0.1°；未校准时返回 0 */
int16_t attitude_get_pitch_deg10(void);

/* 是否处于传感器故障状态（运行中失联） */
bool attitude_is_fault(void);

/* 上电时是否就没有检测到传感器（未接），此时不触发故障冻结 */
bool attitude_is_absent(void);

/* 校准是否已完成 */
bool attitude_is_calibrated(void);

/* 累计读失败次数（调试用） */
uint16_t attitude_get_error_count(void);

#endif /* ATTITUDE_H */
