#ifndef SERVO_MAP_H
#define SERVO_MAP_H

#include <stdbool.h>
#include <stdint.h>

/* 单个关节的映射参数：描述"角度 -> 脉宽"的线性关系。
 * 角度用 0.1° 为单位（与任务书协议一致），900 表示 90.0°。 */
typedef struct {
    int16_t  deg10_min;   /* 机械最小角，0.1° */
    int16_t  deg10_max;   /* 机械最大角，0.1° */
    uint16_t us_min;      /* 对应 deg10_min 的脉宽，µs */
    uint16_t us_max;      /* 对应 deg10_max 的脉宽，µs */
} servo_axis_cfg_t;

/* 映射结果：脉宽 + 是否因越界被钳位 */
typedef struct {
    uint16_t us;
    bool     clamped;
} servo_map_result_t;

/* 角度(0.1°) -> 脉宽(µs)，越界时钳位到端点并置 clamped */
servo_map_result_t servo_map_deg10_to_us(const servo_axis_cfg_t *cfg, int16_t deg10);

/* 判断角度是否在配置范围内（不钳位） */
bool servo_map_is_in_range(const servo_axis_cfg_t *cfg, int16_t deg10);

#endif /* SERVO_MAP_H */
