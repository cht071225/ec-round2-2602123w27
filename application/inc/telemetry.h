#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>

/* 遥测与命令处理（任务书 T5a）
 *
 * - 上行：50Hz 发送 19 字节状态帧（0x10），走 USB CDC
 * - 下行：解析 0x20 目标角 / 0x21 模式 / 0x22 急停 / 0x23 心跳 / 0x24 版本
 *
 * 发送策略：USB 忙或有旧数据未发完时**直接丢弃本帧**，
 * 绝不阻塞控制节拍 —— 这就是任务书要求的"缓冲满时丢弃最旧数据"。 */

void telemetry_init(void);

/* 50Hz 调用：发送一帧状态 */
void telemetry_tick_20ms(void);

/* 把从 USB 收到的字节喂进来（逐字节解析） */
void telemetry_feed_rx(const uint8_t *data, uint16_t len);

/* 统计：已发送帧数 / 因忙丢弃帧数 */
uint32_t telemetry_get_sent_count(void);
uint32_t telemetry_get_dropped_count(void);

#endif /* TELEMETRY_H */
