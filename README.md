# ec-round2-2602123w27

CVIR 机甲大师 2026 电控组二轮考核 —— 四自由度舵机机械臂固件。

> 本仓库为考核提交仓库。AI 使用情况见 [AI.MD](AI.MD)。

---

## 1. 构建

### 环境版本

| 工具 | 版本 |
|---|---|
| STM32CubeMX | 6.18.1 |
| 编译器 | arm-none-eabi-gcc（待填实际版本） |
| CMake | （待填，≥3.22） |
| Ninja | （待填） |
| 目标 MCU | STM32F103C8T6（Cortex-M3，64KB Flash / 20KB RAM） |

### 预设

仓库提供两个预设，定义于 `CMakePresets.json`：

```bash
# Debug（-Og，带调试信息）
cmake --preset Debug
cmake --build --preset Debug

# Release（-O2）
cmake --preset Release
cmake --build --preset Release
```

等价命令（未使用预设时）：

```bash
cmake -S . -B build/Release -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build/Release
```

### 烧录

（待填：使用的下载器与命令，例如 OpenOCD / pyOCD / STM32CubeProgrammer）

```bash
# 示例，待确认
openocd -f interface/stlink.cfg -f target/stm32f1x.cfg \
        -c "program build/Release/ec-round2.elf verify reset exit"
```

---

## 2. 硬件与接线

### 电源

- 舵机：**独立 5～6V 电源**，与主控**共地**，不得从板载 3.3V/5V 取电。
- 上电顺序：先接共地 → 舵机上电 → 主控上电；断电相反。

### 接线表

| 功能 | 主控引脚 | 外设 | 备注 |
|---|---|---|---|
| 底座舵机 PWM | PA6（TIM3_CH1） | SG90 | |
| 肩舵机 PWM | PA7（TIM3_CH2） | SG90 | |
| 肘舵机 PWM | PB0（TIM3_CH3） | SG90 | |
| 夹爪舵机 PWM | PB1（TIM3_CH4） | SG90 | |
| IMU SCL | PB6（I2C1_SCL） | MPU6050 | 400kHz，上拉 4.7k |
| IMU SDA | PB7（I2C1_SDA） | MPU6050 | 400kHz，上拉 4.7k |
| 调试串口 TX | PA9（USART1_TX） | USB-TTL | 115200 8N1 |
| 调试串口 RX | PA10（USART1_RX） | USB-TTL | 115200 8N1 |
| LED | PC13 | 板载 | 低电平点亮 |
| 按键 | PA0 | 板载/外接 | 上拉或下拉待确认 |
| USB D− | PA11 | USB FS | CDC / Custom HID |
| USB D+ | PA12 | USB FS | CDC / Custom HID |

> 上表为依据现有工程整理的初稿，最终以 `.ioc` 与原理图为准。

---

## 3. 通讯协议实现说明

协议依据《任务书 附件一：通讯协议 V1.0》实现，CDC 与 Custom HID 共用同一套帧解析。

### 帧结构

| 偏移 | 字段 | 长度 | 说明 |
|---|---|---|---|
| 0 | 帧头 | 1 | 固定 `0xA5` |
| 1 | 帧类型 | 1 | 见下表 |
| 2 | 载荷长度 N | 1 | 不含帧头/类型/CRC |
| 3 | 载荷 | N | |
| 3+N | CRC8 | 1 | 覆盖第 0 字节至第 3+N−1 字节 |

多字节字段**小端序**；角度单位 **0.1°**，`int16_t`。

### 消息类型

| 类型码 | 名称 | 方向 | 载荷长度 |
|---|---|---|---|
| `0x10` | 状态上报 | 设备 → 上位机 | 19 |
| `0x20` | 目标角度 | 上位机 → 设备 | 11 |
| `0x21` | 模式切换 | 上位机 → 设备 | 1 |
| `0x22` | 急停 | 上位机 → 设备 | 1 |
| `0x23` | 心跳 | 双向 | 1 |
| `0x24` | 版本查询/应答 | 双向 | 2 |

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

### 传输层

- **CDC**：变长字节流，接收方按帧头同步、按长度字段切包（`bsp_usb_cdc.c`）。
- **Custom HID**：固定 64 字节报告，报告 ID 0，一帧一报告，余位补 0（`bsp_usb_hid.c`）。
- 两者实现同一组发送/轮询接口，协议解析代码只有一份（`protocol/`）。

### 超时与故障

| 条件 | 处理 |
|---|---|
| 连续 3s 未收到 `0x20` | 保持姿态，置位 bit5 |
| 连续 3s 未收到心跳 | 保持姿态，置位 bit5 |
| I²C 读失败（NAK/超时） | 1s 内停止运动，置位 bit4 与 bit2 |
| 收到 `0x22` 急停 | 立即停止输出并进入故障态，仅 `0x21` 填 3 可复位 |
| 收到 CRC 错误帧 | 丢弃，不回复，不计入超时 |

---

## 4. 演示视频

（待填链接）

---

## 5. 设计说明

见 [docs/设计说明.md](docs/设计说明.md)。

---

## 6. AI 使用记录

见根目录 [AI.MD](AI.MD)。涉及 AI 辅助的 commit 在 message 末尾标注：

```
AI: 使用 <工具名> 生成 <内容>
Verified: <验证方式>
```
