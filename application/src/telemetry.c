#include "telemetry.h"

#include <stddef.h>
#include <string.h>

#include "attitude.h"
#include "bsp_usb_cdc.h"
#include "interp.h"
#include "joint_cfg.h"
#include "motion.h"
#include "protocol.h"

static uint32_t s_sent_cnt;
static uint32_t s_drop_cnt;

/* 发送一帧（type + 载荷） */
static void send_frame(uint8_t type, const uint8_t *payload, uint8_t len)
{
    uint8_t frame[PROTO_MAX_FRAME];
    const uint8_t n = proto_encode(type, payload, len, frame, sizeof(frame));

    if (n == 0U) {
        return;
    }

    /* 发送失败（未枚举或上一帧还在飞）：丢弃本帧，不阻塞 */
    if (!bsp_usb_cdc_send(frame, n)) {
        s_drop_cnt++;
        return;
    }
    s_sent_cnt++;
}

/* 状态帧：四轴实际角 + 目标角 + 俯仰角 + 状态位 */
static void send_status(void)
{
    int16_t act[4];
    int16_t tgt[4];
    uint8_t payload[PROTO_STATUS_LEN];

    for (uint8_t j = 0U; j < JOINT_NUM; ++j) {
        act[j] = motion_get_actual_deg10(j);
        tgt[j] = motion_get_target_deg10(j);
    }

    proto_fill_status(payload, act, tgt, attitude_get_pitch_deg10(), motion_get_status());
    send_frame(PROTO_MSG_STATUS, payload, PROTO_STATUS_LEN);
}

/* 收到完整帧后的分发 */
static void on_frame(uint8_t type, const uint8_t *payload, uint8_t len)
{
    switch (type) {
    case PROTO_MSG_TARGET: {
        proto_target_t t;
        if ((len != PROTO_TARGET_LEN) || !proto_parse_target(payload, &t)) {
            return;
        }
        if (motion_is_fault()) {
            return;   /* 故障态不接受新目标，必须显式清除 */
        }

        int16_t target[JOINT_NUM];
        for (uint8_t j = 0U; j < JOINT_NUM; ++j) {
            (void)motion_set_target_deg10(j, t.q[j]);   /* 越限在此钳位 */
            target[j] = motion_get_target_deg10(j);
        }

        uint8_t profile = (t.profile <= INTERP_PROFILE_SCURVE) ? t.profile
                                                               : INTERP_PROFILE_SCURVE;
        (void)interp_start(target, t.duration_ms, profile);
        break;
    }

    case PROTO_MSG_MODE: {
        if (len != 1U) {
            return;
        }
        switch (payload[0]) {
        case 0U:   /* 手动 */
        case 1U:   /* 自动 */
            break;
        case 2U:   /* 回零 */
            motion_start_homing();
            break;
        case 3U:   /* 清除故障 */
            motion_set_fault(false);
            break;
        default:
            break;
        }
        break;
    }

    case PROTO_MSG_ESTOP:
        if ((len == 1U) && (payload[0] == 1U)) {
            motion_set_fault(true);   /* 立即停止并进入故障态 */
        }
        break;

    case PROTO_MSG_HEARTBEAT:
        if (len == 1U) {
            send_frame(PROTO_MSG_HEARTBEAT, payload, 1U);   /* 原样回发 */
        }
        break;

    case PROTO_MSG_VERSION: {
        const uint8_t ver[2] = { 0x01U, 0x00U };
        send_frame(PROTO_MSG_VERSION, ver, 2U);
        break;
    }

    default:
        break;
    }
}

void telemetry_init(void)
{
    s_sent_cnt = 0U;
    s_drop_cnt = 0U;
    proto_rx_reset();
}

void telemetry_tick_20ms(void)
{
    send_status();
}

void telemetry_feed_rx(const uint8_t *data, uint16_t len)
{
    if (data == NULL) {
        return;
    }
    for (uint16_t i = 0U; i < len; ++i) {
        proto_rx_feed(data[i], on_frame);
    }
}

uint32_t telemetry_get_sent_count(void)
{
    return s_sent_cnt;
}

uint32_t telemetry_get_dropped_count(void)
{
    return s_drop_cnt;
}
