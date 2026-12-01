#include "protocol.h"

#include <stddef.h>

#include "crc8.h"

/* 接收状态机 */
typedef enum {
    RX_WAIT_HEADER = 0,
    RX_TYPE,
    RX_LEN,
    RX_PAYLOAD,
    RX_CRC,
} rx_state_t;

static rx_state_t s_state = RX_WAIT_HEADER;
static uint8_t    s_type;
static uint8_t    s_len;
static uint8_t    s_idx;
static uint8_t    s_payload[PROTO_MAX_PAYLOAD];
static uint8_t    s_buf[PROTO_MAX_FRAME];   /* 校验 CRC 用的整帧缓存 */
static uint8_t    s_buf_len;

uint8_t proto_encode(uint8_t type, const uint8_t *payload, uint8_t len,
                     uint8_t *out, uint16_t out_size)
{
    const uint16_t total = (uint16_t)len + 4U;

    if ((out == NULL) || (total > out_size) || (len > PROTO_MAX_PAYLOAD)) {
        return 0U;
    }
    if ((len > 0U) && (payload == NULL)) {
        return 0U;
    }

    out[0] = PROTO_HEADER;
    out[1] = type;
    out[2] = len;
    for (uint8_t i = 0U; i < len; ++i) {
        out[3U + i] = payload[i];
    }

    /* CRC 覆盖帧头到载荷末尾 */
    out[3U + len] = crc8(out, (uint32_t)(3U + len));
    return (uint8_t)total;
}

void proto_rx_reset(void)
{
    s_state   = RX_WAIT_HEADER;
    s_idx     = 0U;
    s_buf_len = 0U;
}

void proto_rx_feed(uint8_t byte, proto_frame_cb_t cb)
{
    switch (s_state) {
    case RX_WAIT_HEADER:
        if (byte == PROTO_HEADER) {
            s_buf[0]  = byte;
            s_buf_len = 1U;
            s_state   = RX_TYPE;
        }
        break;

    case RX_TYPE:
        s_type = byte;
        s_buf[s_buf_len++] = byte;
        s_state = RX_LEN;
        break;

    case RX_LEN:
        s_len = byte;
        if (s_len > PROTO_MAX_PAYLOAD) {
            proto_rx_reset();          /* 长度非法，丢帧重新同步 */
            break;
        }
        s_buf[s_buf_len++] = byte;
        s_idx   = 0U;
        s_state = (s_len == 0U) ? RX_CRC : RX_PAYLOAD;
        break;

    case RX_PAYLOAD:
        s_payload[s_idx++] = byte;
        s_buf[s_buf_len++] = byte;
        if (s_idx >= s_len) {
            s_state = RX_CRC;
        }
        break;

    case RX_CRC: {
        const uint8_t expect = crc8(s_buf, (uint32_t)s_buf_len);
        if ((expect == byte) && (cb != NULL)) {
            cb(s_type, s_payload, s_len);
        }
        /* CRC 错误：直接丢弃，不回复，不计入超时（协议第 6 节） */
        proto_rx_reset();
        break;
    }

    default:
        proto_rx_reset();
        break;
    }
}

void proto_fill_status(uint8_t *payload19,
                       const int16_t act[4], const int16_t tgt[4],
                       int16_t pitch, uint8_t status)
{
    if (payload19 == NULL) {
        return;
    }

    proto_wr_i16(&payload19[ST_OFF_Q1_ACT], act[0]);
    proto_wr_i16(&payload19[ST_OFF_Q2_ACT], act[1]);
    proto_wr_i16(&payload19[ST_OFF_Q3_ACT], act[2]);
    proto_wr_i16(&payload19[ST_OFF_Q4_ACT], act[3]);
    proto_wr_i16(&payload19[ST_OFF_Q1_TGT], tgt[0]);
    proto_wr_i16(&payload19[ST_OFF_Q2_TGT], tgt[1]);
    proto_wr_i16(&payload19[ST_OFF_Q3_TGT], tgt[2]);
    proto_wr_i16(&payload19[ST_OFF_Q4_TGT], tgt[3]);
    proto_wr_i16(&payload19[ST_OFF_PITCH], pitch);
    payload19[ST_OFF_STATUS] = status;
}

bool proto_parse_target(const uint8_t *payload11, proto_target_t *out)
{
    if ((payload11 == NULL) || (out == NULL)) {
        return false;
    }

    for (uint8_t i = 0U; i < 4U; ++i) {
        out->q[i] = proto_rd_i16(&payload11[TG_OFF_Q1 + (i * 2U)]);
    }
    out->duration_ms = (uint16_t)((uint16_t)payload11[TG_OFF_DURATION] |
                                  ((uint16_t)payload11[TG_OFF_DURATION + 1U] << 8));
    out->profile     = payload11[TG_OFF_PROFILE];
    return true;
}
