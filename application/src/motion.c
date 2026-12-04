#include "motion.h"

#include <stddef.h>

#include "bsp_pwm.h"
#include "joint_cfg.h"
#include "servo_map.h"

/* 匀速靠近速度：1 个 0.1°/ms = 100°/s，回零时既不太慢也不会甩关节 */
#define MOTION_STEP_DEG10_PER_MS 1

static int16_t s_cur[JOINT_NUM];      /* 当前输出角，0.1° */
static int16_t s_tgt[JOINT_NUM];      /* 目标角，0.1° */
static bool    s_clamp[JOINT_NUM];    /* 越限钳位标志 */
static bool    s_homing;              /* 回零中 */
static bool    s_fault;               /* 故障态 */

/* 把关节角换算成脉宽并输出。
 * 这里做了两道保险：joint_cfg 的方向换算 + servo_map 的再次钳位。 */
static void apply_joint(uint8_t joint, int16_t deg10)
{
    const joint_cfg_t *cfg = &g_joint_cfg[joint];
    int16_t mapped = joint_cfg_apply_dir(joint, deg10);
    servo_map_result_t r = servo_map_deg10_to_us(&cfg->map, mapped);
    bsp_pwm_set_us(joint, r.us);
}

void motion_init(void)
{
    for (uint8_t j = 0U; j < JOINT_NUM; ++j) {
        /* 上电时机构位置未知，直接输出零位脉宽：
         * 这样只有"一次"跳变（到零位），不会出现"先跳到最小角、再爬回零位"的两次动作。
         * 台架调试时务必先把机械臂摆到接近零位再上电。 */
        s_cur[j]   = g_joint_cfg[j].deg10_home;
        s_tgt[j]   = s_cur[j];
        s_clamp[j] = false;
        apply_joint(j, s_cur[j]);
    }
    s_homing = false;   /* 已经在零位，不需要再走回零流程 */
}

void motion_start_homing(void)
{
    for (uint8_t j = 0U; j < JOINT_NUM; ++j) {
        s_tgt[j] = g_joint_cfg[j].deg10_home;
    }
    s_homing = true;
}

bool motion_is_homing(void)
{
    return s_homing;
}

bool motion_set_target_deg10(uint8_t joint, int16_t deg10)
{
    if (joint >= JOINT_NUM) {
        return false;
    }

    const servo_axis_cfg_t *m = &g_joint_cfg[joint].map;
    int16_t clamped = deg10;
    bool    hit     = false;

    /* 软限位钳位：越界就按边界值输出，并记下"发生过钳位" */
    if (clamped < m->deg10_min) {
        clamped = m->deg10_min;
        hit     = true;
    } else if (clamped > m->deg10_max) {
        clamped = m->deg10_max;
        hit     = true;
    }

    if (hit) {
        s_clamp[joint] = true;
    }

    s_tgt[joint] = clamped;
    return hit;
}

int16_t motion_get_target_deg10(uint8_t joint)
{
    return (joint < JOINT_NUM) ? s_tgt[joint] : 0;
}

int16_t motion_get_actual_deg10(uint8_t joint)
{
    return (joint < JOINT_NUM) ? s_cur[joint] : 0;
}

void motion_tick_1ms(void)
{
    bool all_arrived = true;

    for (uint8_t j = 0U; j < JOINT_NUM; ++j) {
        if (s_cur[j] != s_tgt[j]) {
            /* 匀速靠近：每毫秒走一格，接近时逐步减到目标，不会过冲 */
            if (s_cur[j] < s_tgt[j]) {
                int16_t next = (int16_t)(s_cur[j] + MOTION_STEP_DEG10_PER_MS);
                s_cur[j] = (next > s_tgt[j]) ? s_tgt[j] : next;
            } else {
                int16_t next = (int16_t)(s_cur[j] - MOTION_STEP_DEG10_PER_MS);
                s_cur[j] = (next < s_tgt[j]) ? s_tgt[j] : next;
            }
            apply_joint(j, s_cur[j]);
        }

        if (s_cur[j] != s_tgt[j]) {
            all_arrived = false;
        }
    }

    /* 全部到位后回零标志自动清除 */
    if (s_homing && all_arrived) {
        s_homing = false;
    }
}

uint8_t motion_get_status(void)
{
    uint8_t st = 0U;

    if (s_fault) {
        st |= MOTION_ST_FAULT;
    }
    if (s_homing) {
        st |= MOTION_ST_HOMING;
    }
    for (uint8_t j = 0U; j < JOINT_NUM; ++j) {
        if (s_cur[j] != s_tgt[j]) {
            st |= MOTION_ST_MOVING;
            break;
        }
    }
    return st;
}

void motion_set_fault(bool on)
{
    s_fault = on;
    if (on) {
        /* 故障时立刻冻结，保持当前位置；不切断 PWM 是为了托住机械臂，
         * 真正断电由电源开关或急停完成 */
        motion_freeze();
    }
}

bool motion_is_fault(void)
{
    return s_fault;
}

void motion_freeze(void)
{
    for (uint8_t j = 0U; j < JOINT_NUM; ++j) {
        s_tgt[j] = s_cur[j];
    }
    s_homing = false;
}

bool motion_take_clamp_flag(uint8_t joint)
{
    if (joint >= JOINT_NUM) {
        return false;
    }
    bool flag = s_clamp[joint];
    s_clamp[joint] = false;   /* 读一次就清，避免重复上报 */
    return flag;
}

void motion_set_position_deg10(uint8_t joint, int16_t deg10)
{
    if (joint >= JOINT_NUM) {
        return;
    }

    const servo_axis_cfg_t *m = &g_joint_cfg[joint].map;
    int16_t clamped = deg10;

    /* 插补层算出来的位置同样要过软限位（防止参数异常导致越界） */
    if (clamped < m->deg10_min) {
        clamped = m->deg10_min;
        s_clamp[joint] = true;
    } else if (clamped > m->deg10_max) {
        clamped = m->deg10_max;
        s_clamp[joint] = true;
    }

    s_cur[joint] = clamped;
    s_tgt[joint] = clamped;
    apply_joint(joint, clamped);
}
