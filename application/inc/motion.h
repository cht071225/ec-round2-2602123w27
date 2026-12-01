#ifndef MOTION_H
#define MOTION_H

#include <stdbool.h>
#include <stdint.h>

/* 运动层：目标角管理、软限位钳位、回零、状态位（任务书 T3）
 *
 * 角度单位统一为 0.1°，与协议 V1.0 一致。
 * 内部用 1ms 节拍做匀速靠近，避免直接跳变导致甩关节。 */

/* 状态位（与协议 0x10 状态帧的 status 字节定义对齐） */
#define MOTION_ST_AUTO       (uint8_t)(1U << 0)  /* 0=手动 1=自动 */
#define MOTION_ST_HOMING     (uint8_t)(1U << 1)  /* 正在回零 */
#define MOTION_ST_FAULT      (uint8_t)(1U << 2)  /* 故障态 */
#define MOTION_ST_MOVING     (uint8_t)(1U << 3)  /* 正在运动 */
#define MOTION_ST_I2C_FAULT  (uint8_t)(1U << 4)  /* I²C 传感器失效 */
#define MOTION_ST_TIMEOUT    (uint8_t)(1U << 5)  /* 指令超时 */

/* 初始化：四轴归到行程起点，并启动一次回零（上电自动回零） */
void motion_init(void);

/* 1ms 周期调用：推进各轴当前位置，输出对应脉宽 */
void motion_tick_1ms(void);

/* 启动回零流程：四轴目标设为零位，到达后 homing 位自动清除 */
void motion_start_homing(void);
bool motion_is_homing(void);

/* 设置目标角（0.1°）。
 * 返回 true 表示目标角越限、已被钳位到软限位（同时会置位内部钳位标志）。 */
bool motion_set_target_deg10(uint8_t joint, int16_t deg10);

int16_t motion_get_target_deg10(uint8_t joint);
int16_t motion_get_actual_deg10(uint8_t joint);

/* 直接设定当前位置并立即输出脉宽（供插补层 200Hz 驱动使用）。
 * 会把当前值与目标值同时设为 deg10，并做软限位钳位。 */
void motion_set_position_deg10(uint8_t joint, int16_t deg10);

/* 当前状态位组合 */
uint8_t motion_get_status(void);

/* 该关节自上次清零以来是否发生过越限钳位 */
bool motion_take_clamp_flag(uint8_t joint);

/* 故障态管理：进入故障时冻结运动（保持当前位置，不再接受新目标） */
void motion_set_fault(bool on);
bool motion_is_fault(void);

/* 立即冻结：把目标设为当前位置，停止一切运动 */
void motion_freeze(void);

#endif /* MOTION_H */
