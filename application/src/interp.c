#include "interp.h"

#include <math.h>
#include <stddef.h>

#include "motion.h"

/* 各轴的速度/加速度上限（0.1°/s、0.1°/s²）。
 * 900 = 90°/s，1800 = 180°/s²，SG90 空载约 0.1s/60°（600°/s），留足余量。 */
#define INTERP_VMAX_DEG10_PER_S   900.0f
#define INTERP_AMAX_DEG10_PER_S2  1800.0f

#define INTERP_TICK_S             0.005f   /* 200Hz */

static int16_t s_theta0[JOINT_NUM];   /* 起始角 */
static int16_t s_dtheta[JOINT_NUM];   /* 各轴增量 */
static int16_t s_max_delta;           /* 最大增量（>0），用于归一化 */

static uint8_t  s_profile;
static float    s_duration;           /* 实际运动时间 T（s） */
static float    s_t;                  /* 当前时刻 */
static float    s_accel;              /* 梯形用的加速度 A */
static float    s_vel;                /* 梯形用的最大速度 V */
static bool     s_busy;
static uint32_t s_last_duration_ms;

/* 梯形速度曲线的归一化位置 s(t) */
static float trapezoid_s(float t)
{
    const float ta = (s_accel > 0.0f) ? (s_vel / s_accel) : 0.0f;
    const float tc = s_duration - 2.0f * ta;

    if (t <= 0.0f) {
        return 0.0f;
    }
    if (t >= s_duration) {
        return 1.0f;
    }
    if (t < ta) {
        return 0.5f * s_accel * t * t;
    }
    if (t < (ta + tc)) {
        return 0.5f * s_accel * ta * ta + s_vel * (t - ta);
    }
    {
        const float rem = s_duration - t;   /* 减速段对称 */
        return 1.0f - 0.5f * s_accel * rem * rem;
    }
}

/* 五次多项式 S 曲线：s = 10τ³ - 15τ⁴ + 6τ⁵，速度、加速度都连续 */
static float scurve_s(float t)
{
    if (t <= 0.0f) {
        return 0.0f;
    }
    if (t >= s_duration) {
        return 1.0f;
    }
    const float tau = t / s_duration;
    return tau * tau * tau * (10.0f + tau * (-15.0f + 6.0f * tau));
}

void interp_init(void)
{
    s_busy    = false;
    s_t       = 0.0f;
    s_duration = 0.0f;
    s_max_delta = 0;
    s_last_duration_ms = 0U;
    for (uint8_t j = 0U; j < JOINT_NUM; ++j) {
        s_theta0[j] = 0;
        s_dtheta[j] = 0;
    }
}

bool interp_start(const int16_t target[JOINT_NUM], uint16_t duration_ms, uint8_t profile)
{
    if (target == NULL) {
        return false;
    }

    s_profile   = profile;
    s_t         = 0.0f;
    s_busy      = true;
    s_max_delta = 0;

    for (uint8_t j = 0U; j < JOINT_NUM; ++j) {
        s_theta0[j] = motion_get_actual_deg10(j);
        s_dtheta[j] = (int16_t)(target[j] - s_theta0[j]);
        int16_t mag = (s_dtheta[j] >= 0) ? s_dtheta[j] : (int16_t)(-s_dtheta[j]);
        if (mag > s_max_delta) {
            s_max_delta = mag;
        }
    }

    /* 阶跃：直接到目标，没有平滑过程（用于对照，协议里 profile=0） */
    if ((profile == INTERP_PROFILE_STEP) || (s_max_delta == 0)) {
        for (uint8_t j = 0U; j < JOINT_NUM; ++j) {
            motion_set_position_deg10(j, target[j]);
        }
        s_busy = false;
        s_last_duration_ms = 0U;
        return true;
    }

    const float req = (duration_ms > 0U) ? ((float)duration_ms / 1000.0f) : 0.0f;
    /* 归一化后的速度/加速度上限：最大增量的轴决定 s 的斜率上限 */
    const float v_lim = INTERP_VMAX_DEG10_PER_S  / (float)s_max_delta;
    const float a_lim = INTERP_AMAX_DEG10_PER_S2 / (float)s_max_delta;

    if (profile == INTERP_PROFILE_TRAPEZOID) {
        /* 梯形：T = V/A + 1/V，且 V <= sqrt(A)（否则到不了匀速段） */
        const float v_tri = sqrtf(a_lim);          /* 三角形曲线的峰值速度 */
        float t_min = 2.0f / v_tri;                /* 三角形的最短时间 */

        float t = (req > t_min) ? req : t_min;
        if (t <= t_min) {
            s_vel   = v_tri;
            s_accel = a_lim;
            s_duration = t_min;
        } else {
            /* 解 V² - T·A·V + A = 0，取较小根（满足 V <= sqrt(A)） */
            const float b = t * a_lim;
            const float disc = b * b - 4.0f * a_lim;
            float v = (disc > 0.0f) ? ((b - sqrtf(disc)) * 0.5f) : v_tri;
            if (v > v_lim) {                       /* 受速度上限约束 */
                v = v_lim;
                t = v / a_lim + 1.0f / v;
            }
            s_vel   = v;
            s_accel = a_lim;
            s_duration = t;
        }
    } else {
        /* S 曲线：峰值速度 1.875/T，峰值加速度 5.7735/T² */
        float t = req;
        const float t_v = 1.875f / v_lim;
        const float t_a = sqrtf(5.7735f / a_lim);
        if (t < t_v) { t = t_v; }
        if (t < t_a) { t = t_a; }
        if (t <= 0.0f) { t = t_a; }
        s_duration = t;
    }

    s_last_duration_ms = (uint32_t)(s_duration * 1000.0f);
    return true;
}

void interp_tick_5ms(void)
{
    if (!s_busy) {
        return;
    }

    s_t += INTERP_TICK_S;
    if (s_t >= s_duration) {
        s_t = s_duration;
    }

    float s;
    if (s_profile == INTERP_PROFILE_TRAPEZOID) {
        s = trapezoid_s(s_t);
    } else {
        s = scurve_s(s_t);
    }
    if (s < 0.0f) { s = 0.0f; }
    if (s > 1.0f) { s = 1.0f; }

    for (uint8_t j = 0U; j < JOINT_NUM; ++j) {
        float pos = (float)s_theta0[j] + (float)s_dtheta[j] * s;
        motion_set_position_deg10(j, (int16_t)(pos + ((pos >= 0.0f) ? 0.5f : -0.5f)));
    }

    if (s_t >= s_duration) {
        s_busy = false;
    }
}

bool interp_is_busy(void)
{
    return s_busy;
}

int16_t interp_get_pos(uint8_t joint)
{
    return (joint < JOINT_NUM) ? s_theta0[joint] : 0;
}

uint32_t interp_get_last_duration_ms(void)
{
    return s_last_duration_ms;
}
