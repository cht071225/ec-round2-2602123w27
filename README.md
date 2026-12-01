# ec-round2-2602123w27

CVIR 机甲大师 2026 电控组二轮考核 —— 四自由度舵机机械臂固件。

> AI 使用情况见 [AI.MD](AI.MD)；答辩要点见 [docs/答辩手册.md](docs/答辩手册.md)；
> 供电与接口安全检查见 [docs/供电与接口安全检查表.md](docs/供电与接口安全检查表.md)。

---

## 1 环境与版本

| 项目 | 版本 |
|---|---|
| 目标 MCU | STM32F103C8T6（Cortex-M3，64 KB Flash / 20 KB RAM，LQFP48） |
| STM32CubeMX | 6.18.1（固件包 STM32Cube FW_F1 V1.8.7） |
| 编译器 | arm-none-eabi-gcc 14.2.1（Arm GNU Toolchain 14.2.Rel1） |
| CMake | 4.4.5（`cmake_minimum_required 3.22`） |
| Ninja | 1.13.2 |
| C 标准 | C17（`-std=gnu17`） |
| 编译警告 | `-Wall -Wextra`，当前 **0 warning** |

### 预设

```bash
# Debug（-O0 -g3）
cmake --preset Debug
cmake --build --preset Debug

# Release（-O2）
cmake --preset Release
cmake --build --preset Release
```

等价命令：

```bash
cmake -S . -B build/Release -G Ninja -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake
cmake --build build/Release
```

当前占用（Release）：

```
RAM:   7640 B / 20 KB  (37.30%)
FLASH: 29452 B / 64 KB (44.94%)
```

### 烧录

使用 ST-Link V2 + OpenOCD：

```bash
openocd -f interface/stlink.cfg -f target/stm32f1x.cfg \
        -c "adapter speed 950" \
        -c "program build/Release/ec-round2.elf verify reset exit"
```

> 注意：烧录时调试器会暂停 CPU，USB 虚拟串口会掉线；烧完需拔插一次板子 USB 才能恢复。

### 特殊编译开关

```bash
# 纯舵机方向测试固件：绕过插补/回零/限位/协议，四路 PWM 单向慢速转到端点停住
cmake --preset Release -DSERVO_DIR_TEST=ON
```

---

## 2 目录结构

```
Core/             CubeMX 生成（只在 USER CODE 区内改动）
Drivers/          STM32F1 HAL + CMSIS
USB_DEVICE/       CubeMX 生成的 USB 设备协议栈
Middlewares/      STM32 USB Device Library
bsp/              板级驱动：led / key / uart / usb_cdc / pwm
application/      应用层：selfcheck / servo_map / joint_cfg / motion / interp / attitude / telemetry
protocol/         协议层：crc8 / protocol（帧编解码与解析）
components/       可复用组件：mpu6050 驱动
docs/             设计说明、检查表、答辩手册、自查表
cmake/            CubeMX 生成的工具链文件（不得手改）
```

依赖方向：`application → bsp/components/protocol → HAL`，反向不依赖。

---

## 3 硬件与接线

### 电源

- 舵机使用**独立 5~6V 电源**（本方案用 12V/2A 适配器接扩展板 DC 座，板载 Buck 降到 5V）
- 舵机电源与主控**只共地，不共正极**
- 上电顺序：先接共地 → 舵机上电 → 主控上电；断电相反

详细论证见 [供电与接口安全检查表](docs/供电与接口安全检查表.md)。

### 接线表

| 功能 | 主控引脚 | 外设 | 备注 |
|---|---|---|---|
| 底座舵机 PWM | **PA6**（TIM3_CH1） | SG90 | 500~2500µs / 50Hz |
| 肩舵机 PWM | **PA7**（TIM3_CH2） | SG90 | 同上 |
| 肘舵机 PWM | **PB0**（TIM3_CH3） | SG90 | 同上 |
| 夹爪舵机 PWM | **PB1**（TIM3_CH4） | SG90 | 同上 |
| IMU SCL | **PB6**（I2C1_SCL） | MPU6050 | 400kHz，模块自带 4.7k 上拉 |
| IMU SDA | **PB7**（I2C1_SDA） | MPU6050 | 同上 |
| 调试串口 TX | **PA9**（USART1_TX） | USB-TTL | 115200 8N1 |
| 调试串口 RX | **PA10**（USART1_RX） | USB-TTL | 115200 8N1 |
| LED | **PC13** | 板载 | 低电平点亮 |
| 按键 | **PA0** | 外接/杜邦线 | 内部上拉，按下接 GND |
| USB D− | **PA11** | USB FS | CDC，VID 0x0483 / PID 0x5740 |
| USB D+ | **PA12** | USB FS | 同上 |
| SWD | PA13 / PA14 | ST-Link | DIO / CLK |

### 关节标定

四个关节的角度范围、零位、方向全部集中在 [application/src/joint_cfg.c](application/src/joint_cfg.c)，
算法代码不出现任何硬编码角度 —— 换机构只改这张表。

---

## 4 通讯协议实现

严格按《任务书 附件一 通讯协议 V1.0》，CDC 与 Custom HID（预留）共用同一套帧解析。

### 帧结构

| 偏移 | 字段 | 长度 | 说明 |
|---|---|---|---|
| 0 | 帧头 | 1 | 固定 `0xA5` |
| 1 | 帧类型 | 1 | 见下表 |
| 2 | 载荷长度 N | 1 | 不含帧头/类型/CRC |
| 3 | 载荷 | N | |
| 3+N | CRC8 | 1 | 覆盖第 0 字节至第 3+N−1 字节 |

多字节字段**小端序**；角度单位 **0.1°**（`int16_t`，900 = 90.0°）。

### 消息类型

| 类型码 | 名称 | 方向 | 载荷 |
|---|---|---|---|
| `0x10` | 状态上报 | 设备 → 上位机 | 19 字节，50Hz |
| `0x20` | 目标角度 | 上位机 → 设备 | 11 字节 |
| `0x21` | 模式切换 | 上位机 → 设备 | 1 字节 |
| `0x22` | 急停 | 上位机 → 设备 | 1 字节 |
| `0x23` | 心跳 | 双向 | 1 字节 |
| `0x24` | 版本查询/应答 | 双向 | 2 字节 |

### 状态位（`0x10` 载荷偏移 18）

| 位 | 含义 |
|---|---|
| bit0 | 0 = 手动，1 = 自动 |
| bit1 | 正在回零 |
| bit2 | 故障态 |
| bit3 | 正在运动 |
| bit4 | I²C 传感器失效 |
| bit5 | 指令超时 |
| bit6~7 | 保留，填 0 |

### CRC8

多项式 `0x07`，初值 `0x00`，不反射，输出不异或。

**实现已与任务书第 8 节的 5 个示例帧逐字节比对一致**：

```
A5 10 13 ... 01 7B 00 01 A8    状态
A5 20 0B ... F4 01 02 AB       目标角
A5 21 01 02 82                 模式
A5 22 01 01 36                 急停
A5 24 02 01 00 4B              版本
```

### 传输层策略

- **上行**：50Hz 发送 19 字节状态帧；发送前检查 USB 是否已枚举、上一帧是否发完，
  忙则**丢弃本帧**，绝不阻塞控制节拍（任务书 T5a 要求"缓冲满时丢弃最旧数据"）
- **下行**：USB 接收回调逐字节喂入状态机，按帧头同步、按长度切包、CRC 校验，
  CRC 错误的帧直接丢弃且不回复
- **USB 上只走二进制帧**，文字调试信息仅走 USART1

---

## 5 任务完成情况

| 编号 | 任务 | 状态 |
|---|---|---|
| T0 | 板级自检与供电确认 | ✅ |
| T1 | 单轴 PWM 驱动 | ✅ |
| T2 | 多轴联动与插补 | ✅ |
| T3 | 标定与限位保护 | ✅ |
| T4 | I²C 姿态检测 | 🟡 驱动/校准/故障保护已实现，整机联调待机械臂组装 |
| T5a | CDC 虚拟串口上报 | 🟡 协议实现完成并比对一致，实机联调待机械臂组装 |
| T5b / T6 / A1 / A2 | 选做 | ❌ 未做 |

---

## 6 演示视频

（待录制后填写链接）

---

## 7 AI 使用记录

见根目录 [AI.MD](AI.MD)。涉及 AI 辅助的 commit 在 message 末尾标注：

```
AI: 使用 <工具名> 生成 <内容>
Verified: <验证方式>
```
