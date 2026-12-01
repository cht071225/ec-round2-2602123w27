#include "servo_map.h"

#include <stddef.h>

servo_map_result_t servo_map_deg10_to_us(const servo_axis_cfg_t *cfg, int16_t deg10)
{
    servo_map_result_t result = { .us = 0U, .clamped = false };

    if (cfg == NULL) {
        return result;
    }

    int16_t angle = deg10;
    if (angle < cfg->deg10_min) {
        angle          = cfg->deg10_min;
        result.clamped = true;
    } else if (angle > cfg->deg10_max) {
        angle          = cfg->deg10_max;
        result.clamped = true;
    }

    /* 线性插值：
     *   us = us_min + (angle - deg10_min) * (us_max - us_min) / (deg10_max - deg10_min)
     *
     * 用 int32_t 中间量：角度差最大 1800，脉宽差最大 2000，
     * 乘积最大 3.6e6，不会溢出。 */
    const int32_t angle_span = (int32_t)(cfg->deg10_max - cfg->deg10_min);
    const int32_t us_span    = (int32_t)(cfg->us_max - cfg->us_min);

    int32_t us = (int32_t)cfg->us_min;
    if (angle_span != 0) {
        us += ((int32_t)(angle - cfg->deg10_min) * us_span) / angle_span;
    }

    /* 二次保护：即使配置写错，也不允许超出舵机行程 */
    if (us < (int32_t)cfg->us_min) {
        us = (int32_t)cfg->us_min;
    } else if (us > (int32_t)cfg->us_max) {
        us = (int32_t)cfg->us_max;
    }

    result.us = (uint16_t)us;
    return result;
}

bool servo_map_is_in_range(const servo_axis_cfg_t *cfg, int16_t deg10)
{
    if (cfg == NULL) {
        return false;
    }
    return (deg10 >= cfg->deg10_min) && (deg10 <= cfg->deg10_max);
}
