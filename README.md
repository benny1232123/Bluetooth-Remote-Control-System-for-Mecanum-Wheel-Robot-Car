# Bluetooth Remote Control System for a Mecanum-Wheel Robot Car

[![build](https://github.com/benny1232123/Bluetooth-Remote-Control-System-for-Mecanum-Wheel-Robot-Car/actions/workflows/build.yml/badge.svg)](https://github.com/benny1232123/Bluetooth-Remote-Control-System-for-Mecanum-Wheel-Robot-Car/actions/workflows/build.yml)
[![license](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
![mcu](https://img.shields.io/badge/MCU-STM32F103ZET6-03234b)
![toolchain](https://img.shields.io/badge/toolchain-Keil%20MDK%20%7C%20arm--none--eabi--gcc-555)

基于 STM32F103ZET6 的四轮麦克纳姆轮机器人固件：蓝牙遥控全向移动、四轮编码器闭环调速、
步进电机升降台、三自由度舵机机械臂（云台 / 载物盘 / 爪子），以及两套自动取放流程。
上位机通过蓝牙串口发送单字符指令，MCU 以 100 Hz 控制环执行运动学解算与 PID 调速，
以 10 Hz 完成心跳、超时保护与自动任务状态机。

*[English summary ↓](#english)*

---

## 1. 系统概览

| 项目 | 说明 |
|------|------|
| 主控 | STM32F103ZET6，72 MHz，512 KB Flash / 64 KB RAM |
| 底盘 | 四轮麦克纳姆轮，全向平移 + 原地自转 |
| 驱动 | 2× TB6612FNG（4 通道），TIM8 四路 PWM + 8 根方向线 |
| 反馈 | 4× 增量式编码器（TIM2/3/4/5 编码器模式），WIT 陀螺仪（USART3） |
| 执行机构 | Emm_V5 闭环步进（升降台，USART2）+ 3× 舵机（TIM1 CH1/CH2/CH4） |
| 交互 | 蓝牙串口（UART5，9600 bps）+ 240×320 SPI TFT 实时监控 + 4 按键 |
| 构建 | Keil MDK（原有工程）或 arm-none-eabi-gcc（`make`）+ GitHub Actions |

## 2. 系统框图

```mermaid
flowchart LR
  subgraph 手机/上位机
    BT[蓝牙串口 App]
  end

  BT -- "单字符指令 9600 bps" --> U5[UART5<br/>PC12 / PD2]

  subgraph MCU[STM32F103ZET6]
    U5 --> ISR[UART5 中断<br/>BT_ApplyCommand]
    ISR --> CMD[意图状态<br/>vx / vy / w / 升降 / 舵机目标]
    T6[TIM6 100 Hz] --> LOOP[控制环<br/>RobotCalculate → mecanum → PID]
    T7[TIM7 10 Hz] --> HK[心跳 H / 超时保护 / 舵机平滑 / 自动任务状态机]
    CMD --> LOOP
    LOOP --> PWM[TIM8 四路 PWM]
    HK --> U5
  end

  PWM --> D1[TB6612 ×2] --> M[4× 直流减速电机 + 编码器]
  M --> ENC[TIM2/3/4/5 编码器计数] --> LOOP
  IMU[WIT 陀螺仪] -- "0x55 0x52 帧" --> U3[USART3] --> LOOP
  HK -- "速度模式指令" --> U2[USART2 115200] --> STEP[Emm_V5 步进 + 升降台]
  T7 --> SERVO[TIM1 CH1/2/4] --> ARM[爪子 / 载物盘 / 云台]
  LOOP --> LCD[SPI2 240×320 TFT 状态页]
```

## 3. 主要特性

- **全向运动**：标准麦轮逆运动学 `v_wheel = f(vx, vy, ω)`，支持平移、斜移、原地旋转与组合运动。
- **速度闭环**：每轮独立增量式 PID，编码器测速每 10 ms 更新一次，输出限幅到 TB6612 安全占空比。
- **航向保持**：陀螺仪闭环（`car_yaw_pid`）与位置闭环（`position_pid_x/y`）两套模式，可在速度直控与位置控制之间切换。
- **升降台**：Emm_V5 闭环步进，速度模式持续升降 / 位置模式定距移动，支持堵转复位与零点重置。
- **机械臂**：云台（带 70/180/210/250 四个预设位）、载物盘（三工位循环）、爪子（开/合），全部 10 Hz 平滑插值，不会跳变。
- **安全机制**：链路失联 0.2 s 自动停车并停止升降台；`0` 指令全局急停；超时停车后不会自行恢复。
- **自动任务**：两套取放流程（正向 9 态 / 反向 7 态），由 10 Hz 状态机驱动，全程可被 `0` 打断。

## 4. 快速开始

### 4.1 硬件

最小系统 = STM32F103ZET6 开发板 + 12 V 电池 + 2× TB6612 + 4× 编码电机 + Emm_V5 步进（升降台）+ 3× 舵机 + 蓝牙模块（HC-05/06 或 BLE 透传）。

完整引脚分配、供电与注意事项见 **[docs/HARDWARE.md](docs/HARDWARE.md)**。

### 4.2 用 Keil 构建

1. 打开 `PROJECT/TOUCH.uvprojx`（MDK-ARM V5）；
2. 确认器件为 `STM32F103ZE`、宏定义 `STM32F10X_HD, USE_STDPERIPH_DRIVER`；
3. Build → 烧录 `OBJ/TOUCH.hex`。

### 4.3 用 GCC 构建（无需 Keil）

```bash
# 依赖：arm-none-eabi-gcc（Arm GNU Toolchain 10+）、make
make            # → build/TOUCH.elf / .hex / .bin，并打印 Flash/RAM 占用
make clean
```

构建流水线见 [.github/workflows/build.yml](.github/workflows/build.yml)：每次 push 自动编译并上传固件 artifact；
推送 `v*` 标签会触发 [release.yml](.github/workflows/release.yml) 自动发布 Release。

> Keil 工程与 GCC 构建共用同一份源码。两者差异只在 `platform/`：
> GCC 使用 `platform/startup_stm32f103ze.s` + `STM32F103ZE_FLASH.ld`，Keil 使用 `CORE/startup_stm32f10x_hd.s` + `TOUCH.sct`。

### 4.4 运行单元测试

```bash
make test        # 用主机编译器构建并运行 logic/ 层测试，无需交叉工具链
```

覆盖麦轮正逆解、里程计、增量/位置 PID、指令解码、舵机插值、链路超时（含 32 位回绕）、
WIT 帧与 QR 帧解析，以及一条**闭环仿真**（指令 → 逆解 → 四路 PID → 一阶电机模型 → 正解），
约 1.3 万条断言；舵机插值部分与原始实现做了穷举对拍。CI 中作为独立作业运行。

### 4.5 蓝牙连接

| 项目 | 值 |
|------|-----|
| 串口 | UART5（TX=PC12，RX=PD2），宏 `BT_USE_UART5` 可切到 USART1 |
| 波特率 | 9600 8N1 |
| 心跳 | MCU 每 0.2 s 发送 `H` |
| 超时 | 0.2 s 内未收到任何字节 → 停车 + 停止升降台 |

## 5. 指令速查

**大小写语义**：小写 = 按下（开始动作），大写 = 松开（停止动作）；点动类指令只响应小写。

| 类别 | 指令 | 动作 |
|------|------|------|
| 行驶 | `f` `b` `l` `r` `a` `d` | 前 / 后 / 左移 / 右移 / 左旋 / 右旋（按住持续） |
| 停车 | `s` `x` | 立即停车 |
| 急停 | `0` | 停车 + 停升降台 + 终止自动任务 + 三路舵机锁定 |
| 升降台 | `u` `n` `v` `z` `6` | 升 / 降 / 慢速下降 / 停止 / 零点重置（卡死时用） |
| 云台 | `j` `k` `c` `h` `w` `g` `i` | 左 / 右微调，居中，预设 210 / 180 / 250 / 70 |
| 载物盘 | `q` `e` | 左 / 右一步 |
| 爪子 | `o` `p` | 张开 / 闭合 |
| 自动任务 | `m` `t` `y` | 正向取放（云台 → 250 / 210 / 180） |
| 反向任务 | `3` `4` `5` | 反向取放（云台 → 250 / 210 / 180） |

完整协议（含 WIT 帧、二维码帧、Emm_V5 帧）见 **[docs/PROTOCOL.md](docs/PROTOCOL.md)**。

## 6. 软件架构

```mermaid
flowchart TB
  subgraph 应用层
    A1[BT_ApplyCommand<br/>指令 → 意图]
    A2[自动取放状态机<br/>flag_do_task]
    A3[LCD 监控页]
  end
  subgraph 控制层
    C1[RobotCalculate<br/>编码器 → 底盘速度]
    C2[mecanum<br/>逆运动学]
    C3[IncrementalPID<br/>四轮速度环]
    C4[PositionPID / YawPID]
  end
  subgraph 驱动层
    D1[TIM8 PWM + TB6612]
    D2[TIM2-5 编码器]
    D3[TIM1 舵机]
    D4[Emm_V5 步进]
    D5[UART 收发]
    D6[SPI2 TFT]
  end
  A1 --> C4 --> C2 --> C3 --> D1
  D2 --> C1 --> C4
  A2 --> D3
  A2 --> D4
  A3 --> D6
```

任务划分、状态机迁移图、控制参数表见 **[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)**。

## 7. 目录结构

```
├── USER/                 # main.c（中断 + 主循环）、中断向量实现、时钟配置
├── HARDWARE/             # 板级驱动：电机、编码器、PID、舵机、步进、串口、TFT
├── logic/                # 无 HAL 依赖的纯逻辑：麦轮逆解、指令解码、舵机插值、超时、帧解析
├── tests/host/           # 纯逻辑层的主机端单元测试（make test）
├── SYSTEM/               # 延时与 sys 兼容层（delays, NVIC 旧接口）
├── STM32F10x_FWLib/      # ST 标准外设库 V3.5.0
├── CORE/                 # CMSIS-Core（CM3）与 Keil 启动文件
├── PROJECT/              # Keil MDK 工程（TOUCH.uvprojx）
├── platform/             # GCC 启动文件与链接脚本（仅 make 使用）
├── docs/                 # 架构 / 协议 / 硬件文档
├── tools/                # 一次性维护脚本（源码编码统一）
├── main.py               # 早期 OpenMV 视觉脚本（Hough 圆检测 → C..X..Y 帧），未合入主线
├── 引脚.txt              # 供电备注（12 V 电池直接供电机）
├── Makefile              # 可复现构建 + make test
├── CHANGELOG.md          # 工程化改造记录
├── LICENSE               # MIT
└── .github/workflows/    # CI：构建与发布
```

## 8. 已知限制

这些是当前固件的真实状态，写在这里以免误用：

1. **码盘口径**：`ENCODER_ACCURACY = 53760` 与 `ENCODER_TIME_S = 0.01` 是按 4 倍频、减速比标定的经验值；
   速度单位是"每 10 ms 的编码器计数换算值"，未做物理量（m/s）标定。换电机需重新整定。
2. **PA15 复用冲突**：`Encoder_Init()` 将 PA15 配置为 TIM2_CH1 编码器输入，`Button_Control_init()` 又将 PA15
   配置为按键输入，后执行者生效。若后右轮测速异常，先查此处。
3. **PA9 复用**：USART1_TX 与舵机 TIM1_CH2 同为 PA9。默认 `BT_USE_UART5 = 1` 不启用 USART1，因此不影响；
   若改为 `BT_USE_UART5 = 0`，两者会冲突。
4. **自动任务计时**：状态机用 `Timer7_count` 清零作为延时，运行期间心跳与超时判定会被一并重置，
   任务执行中蓝牙失联不会触发超时停车（可用 `0` 手动急停）。
5. **测试覆盖有限**：逆解/正解、里程计、PID、指令解码、舵机插值、超时、帧解析已有约 1.3 万条主机端断言，
   控制律还用一阶电机模型做过闭环仿真；但模型参数不是真实电机，整链仍需上机整定。
6. **速度档未实现**：协议表里没有 `1`/`2` 指令的对应分支，行驶速度固定为 `BT_FINE_VEL`。
7. **源码编码**：除 `HARDWARE/font.h` 外均为 UTF-8。`font.h` 保持 GBK，因为其 `Index`
   字段用 GBK 双字节字符串字面量作为字库键，转码会破坏汉字显示。
8. **少量注释仍是乱码**：约 70 行注释在早期一次有损转码中丢失过字节，无法自动还原。
9. **视觉脚本未接线**：`main.py` 是早期 OpenMV 摄像头脚本（Hough 圆检测，输出 `C..X..Y` 帧），属未合入主线的探索；当前固件没有任何解析/使用该帧的路径（USART3 已用于 WIT 陀螺仪）。

## 9. Roadmap

- [x] 将 `mecanum()`、协议解析、超时状态机抽成无 HAL 依赖的纯逻辑模块，并补主机端单元测试
- [x] 统一源码编码为 UTF-8，消除乱码（`font.h` 例外）
- [x] 把 `RobotCalculate` 与 PID 也推进 `logic/`，用主机端仿真覆盖整条控制链
- [ ] 解决 PA15 / PA9 引脚复用冲突
- [ ] 增加里程计（odometry）与航向角融合，替代当前"编码器直读 + 陀螺仪单环"结构
- [ ] 自动任务改为事件驱动（等待到位回执）而非固定延时

## 10. 许可证

MIT，见 [LICENSE](LICENSE)。

---

<a id="english"></a>
## English

Firmware for a four-wheel mecanum-wheel robot based on STM32F103ZET6. A single-character
Bluetooth protocol drives omni-directional motion, a stepper-driven lift and a three-servo
manipulator; a 100 Hz control loop runs encoder-based closed-loop speed control with
per-wheel incremental PID, while a 10 Hz housekeeping loop handles heartbeat, link-loss
protection and two scripted pick-and-place sequences. A 240×320 SPI TFT shows live state.

The firmware builds both from the original Keil MDK project (`PROJECT/TOUCH.uvprojx`) and
from scratch with `arm-none-eabi-gcc` via `make`; GitHub Actions compiles every push and
publishes hex/bin on tagged releases. Architecture, protocol and pinout are documented
under [`docs/`](docs/). Known limitations are listed in section 8 above — notably that the
speed unit is not calibrated to physical units and that PA15/PA9 are multiplexed between
peripherals.
