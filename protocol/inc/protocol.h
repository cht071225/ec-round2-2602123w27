#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

/* 通讯协议 V1.0（任务书附件一）
 *
 * 帧结构：
 *   [0]  帧头 0xA5
 *   [1]  帧类型
 *   [2]  载荷长度 N
 *   [3..3+N-1] 载荷
 *   [3+N] CRC8（覆盖第 0 字节到第 3+N-1 字节）
 *
 * 多字节字段小端序；角度单位 0.1°，int16。 */

#define PROTO_HEADER        0xA5U
#define PROTO_MAX_PAYLOAD   32U
#define PROTO_MAX_FRAME     (PROTO_MAX_PAYLOAD + 4U)

/* 消息类型 */
#define PROTO_MSG_STATUS    0x10U   /* 设备 -> 上位机，19 字节 */
#define PROTO_MSG_TARGET    0x20U   /* 上位机 -> 设备，11 字节 */
#define PROTO_MSG_MODE      0x21U   /* 模式切换，1 字节 */
#define PROTO_MSG_ESTOP     0x22U   /* 急停，1 字节 */
#define PROTO_MSG_HEARTBEAT 0x23U   /* 心跳，1 字节 */
#define PROTO_MSG_VERSION   0x24U   /* 版本，2 字节 */

#define PROTO_STATUS_LEN    19U
#define PROTO_TARGET_LEN    11U

/* 状态帧载荷（19 字节）的字段偏移 */
#define ST_OFF_Q1_ACT       0U
#define ST_OFF_Q2_ACT       2U
#define ST_OFF_Q3_ACT       4U
#define ST_OFF_Q4_ACT       6U
#define ST_OFF_Q1_TGT       8U
#define ST_OFF_Q2_TGT       10U
#define ST_OFF_Q3_TGT       12U
#define ST_OFF_Q4_TGT       14U
#define ST_OFF_PITCH        16U
#define ST_OFF_STATUS       18U

/* 目标帧载荷（11 字节）的字段偏移 */
#define TG_OFF_Q1           0U
#define TG_OFF_Q2           2U
#define TG_OFF_Q3           4U
#define TG_OFF_Q4           6U
#define TG_OFF_DURATION     8U
#define TG_OFF_PROFILE      10U

/* 目标帧解析结果 */
typedef struct {
    int16_t  q[4];         /* 四轴目标角，0.1° */
    uint16_t duration_ms;  /* 期望运动时间，0 表示按最大速度 */
    uint8_t  profile;      /* 0 阶跃 / 1 梯形 / 2 S 曲线 */
} proto_target_t;

/* 收到完整且 CRC 正确的帧时回调 */
typedef void (*proto_frame_cb_t)(uint8_t type, const uint8_t *payload, uint8_t len);

/* 打包一帧，返回总长度（含帧头与 CRC）；失败返回 0 */
uint8_t proto_encode(uint8_t type, const uint8_t *payload, uint8_t len,
                     uint8_t *out, uint16_t out_size);

/* 逐字节喂入接收数据，内部按状态机找帧头、校验 CRC、回调 */
void proto_rx_reset(void);
void proto_rx_feed(uint8_t byte, proto_frame_cb_t cb);

/* 把四轴角度写入状态帧载荷（小端序） */
void proto_fill_status(uint8_t *payload19,
                       const int16_t act[4], const int16_t tgt[4],
                       int16_t pitch, uint8_t status);

/* 解析目标帧载荷（调用前已确认长度与 CRC） */
bool proto_parse_target(const uint8_t *payload11, proto_target_t *out);

/* 小端序读写辅助 */
static inline int16_t proto_rd_i16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline void proto_wr_i16(uint8_t *p, int16_t v)
{
    p[0] = (uint8_t)((uint16_t)v & 0xFFU);
    p[1] = (uint8_t)(((uint16_t)v >> 8) & 0xFFU);
}

#endif /* PROTOCOL_H */
