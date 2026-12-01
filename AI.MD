# AI 使用记录

依据《任务书 附件三：AI 使用记录规范》编写。

## 1 使用的工具

| 项目 | 内容 |
|---|---|
| 工具名称 | DeepSeek Harness（DSH）桌面客户端 |
| 底层模型 | DeepSeek（对话式编码助手） |
| 使用时段 | 2026-11-29 起，至提交前 |
| 使用范围 | 工程骨架、驱动与协议代码初稿、文档草稿、调试排错建议 |

## 2 使用记录

> 每条记录对应一次实际使用。`commit` 列填该次产出所在提交的短哈希；
> 若产出未采用，`是否采用` 填「否」并在第 3 节说明原因。

| 日期 | 涉及文件/模块 | 用途 | 是否采用 | 验证方式 | commit |
|---|---|---|---|---|---|
| 2026-11-29 | `.gitignore` | 按任务书 2.4 禁止项生成忽略规则 | 是 | `git status` 确认 build/ 与 *.o 未进入暂存区 | `c0169eb` |
| 2026-11-29 | `README.md` | 按任务书 5.1 生成 README 骨架（预设/版本/接线/协议/AI.MD 链接） | 是 | 逐条对照任务书 5.1 检查栏目完整性 | `c0169eb` |
| 2026-11-29 | `.clangd` | 配置 compile_commands 索引路径 | 是 | 生成 compile_commands.json 后 clangd 能跳转定义 | `c0169eb` |
| 2026-11-29 | `AI.MD` | 生成本文件骨架 | 是 | 对照附件三必备栏目自查 | `c0169eb` |
| 2026-11-29 | `docs/合规性自查表.md` | 对照任务书逐条审查现有工程 | 是 | 人工复核每条结论对应的文件证据 | `c0169eb` |
| 2026-11-30 | `ec-round2.ioc` | 生成 CubeMX 工程配置（RCC 72MHz / USART1 / GPIO） | 是 | CubeMX CLI `config load` + `project generate` 成功 | `6e7997d` |
| 2026-11-30 | `CMakeLists.txt` | C 标准 11 → 17，追加 `-Wall -Wextra` | 是 | `compile_commands.json` 确认 `-std=gnu17 -Wall -Wextra` | `6e7997d` |
| 2026-11-30 | 构建与烧录流程 | 用 openocd + ST-Link V2 烧录 `.elf` | 是 | openocd 输出 `Verified OK`；SWD 读回 PC 确认运行 | `6e7997d` |
| 2026-11-30 | `ec-round2.ioc` | 指导 CubeMX 图形界面配置 TIM3 四路 PWM 与 I2C1 400kHz | 是 | 生成 `MX_TIM3_Init`/`MX_I2C1_Init`；寄存器读回 PSC=71、ARR=19999、CCR=1500 | `9501e88` |
| 2026-11-30 | `bsp/`、`application/selfcheck` | T0 板级自检、LED 心跳、按键消抖、串口打印 | 是 | 实机 LED 1Hz、按键翻转；COM6 收到自检帧（SYSCLK=72000000Hz、RESET=POR） | `519dde7` |
| 2026-11-30 | `bsp/bsp_usb_cdc`、`docs/供电与接口安全检查表.md` | USB CDC 封装与供电安全检查表 | 是 | COM6 收到自检信息；检查表对照任务书 1.5 六项 | `b96c61a` |
| 2026-12-01 | `bsp/bsp_pwm`、`application/servo_map`、`joint_cfg` | 角度到脉宽的线性映射，参数集中配置 | 是 | 读 TIM3 寄存器 CCR1..4=1500；舵机实机转动 | `d5b8859` |
| 2026-12-01 | `application/motion` | 上电回零、软限位钳位、状态位（T3） | 是 | 200°/-30° 目标被钳到 1800/0 并置标志；匀速回零无甩动 | `b109cf8` |
| 2026-12-01 | `application/interp` | 四轴归一化插补，梯形/S 曲线（T2） | 是 | 实测 max step=0.5°/tick（无阶跃）；90°→1875ms、180°→3750ms 与公式一致 | `a7a939a` |
| 2026-12-01 | `components/mpu6050`、`application/attitude`、`protocol/`、`application/telemetry` | T4 姿态检测与 T5a 协议帧上报 | 是 | 协议实现与任务书 5 个示例帧逐字节一致（CRC 全对）；Release 构建 0 warning | `91d0d97` |

## 3 未采用的部分

| 方案 | 放弃原因 |
|---|---|
| 沿用旧工程的 Makefile 构建 | 任务书 2.1/2.2 强制 CubeMX 的 CMake 工具链 + Ninja + 预设，Makefile 不满足 G1 |
| 在旧的三轴工程上直接加夹爪 | 旧工程为 Makefile 结构且缺少 USB/I²C 外设，改造量大于用 CubeMX 重新生成 |
| 手写 `.ioc` 的 TIM3/I2C1 参数键 | 手写的键名不被 CubeMX 识别，IP 被丢弃；改为在图形界面配置后由 CubeMX 自己写 `.ioc` |
| 长按按键切换"测试模式" | 用户只需要单向观察舵机方向，改为编译开关 `SERVO_DIR_TEST` 生成独立测试固件，不侵入控制逻辑 |

## 4 声明

本人能够解释本仓库中每一处与 AI 相关的代码与文档，包括其原理、边界条件与失效表现。
AI 仅用于生成骨架、文档草稿与排错建议；所有功能实现均经本人编译、烧录与实测验证，
验证方式记录于第 2 节。
