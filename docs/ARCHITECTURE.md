# 软件架构

本文描述固件的运行时结构、控制链路与状态机。所有数值均取自当前源码，改代码时请同步更新本文件。

## 1. 运行模型

固件没有 RTOS，采用"主循环 + 两个定时器中断 + 串口中断"的前后台结构。

| 执行体 | 频率 | 周期 | 职责 |
|--------|------|------|------|
| `TIM6_IRQHandler` | 100 Hz | 10 ms | 读编码器 → 换算轮速 → 底盘速度 → 逆解 → 四轮 PID → PWM 输出 → 舵机输出 → 按键扫描 |
| `TIM7_IRQHandler` | 10 Hz | 100 ms | 心跳 `H`、链路超时保护、舵机平滑插值、自动取放状态机、LED 指示 |
| `main()` 主循环 | 自由 | — | 刷新 TFT 状态页、按键复位逻辑、`LED1` 闪烁 |
| `UART5/USART1 IRQ` | 事件 | — | 收到 1 字节即调用 `BT_ApplyCommand()` 修改意图，并原样回显 |
| `USART2 IRQ` | 事件 | — | 收集 Emm_V5 应答（按长度计数的简单帧同步） |
| `USART3 IRQ` | 事件 | — | WIT 陀螺仪 11 字节帧解析（0x55 0x52 帧头） |
| `UART4 IRQ` | 事件 | — | 仅接收缓存，当前未参与控制 |

中断优先级分组为 2 位抢占 / 2 位子优先级：TIM6 为 (3,2)，TIM7 为 (5,4)，串口中断默认更低。
控制环（TIM6）优先于业务环（TIM7），保证 10 ms 周期不被状态机阻塞。

> 注意：`main()` 中 `delay_ms(1)` 与 TFT 刷屏都在主循环里，不参与实时性保证；
> 所有控制相关动作都必须在 TIM6/TIM7 中完成。

## 2. 分层与依赖

```mermaid
flowchart TB
  subgraph L1[应用层 USER/main.c]
    BT[BT_ApplyCommand<br/>指令解析与意图维护]
    TASK[flag_do_task<br/>自动取放状态机]
    HMI[LCD 状态页]
  end
  subgraph L2[算法与逻辑层]
    RC[RobotCalculate<br/>适配器]
    PID[IncrementalPID / PositionPID<br/>适配器]
    subgraph LOGIC[logic/ 无 HAL 依赖]
      MK[mecanum_solve / mecanum_forward<br/>正逆运动学]
      OD[odometry_step<br/>码盘 → 位移]
      PD[incremental / position pid]
      BC[bt_decode<br/>指令解码]
      SS[servo_slew<br/>舵机插值]
      LM[link_monitor<br/>心跳 / 超时]
      FR[wit_feed / qr_feed<br/>串口帧解析]
    end
  end
  subgraph L3[驱动层 HARDWARE]
    TB[TB6612 方向 + TIM8 PWM]
    ENC[TIM2/3/4/5 编码器]
    SV[TIM1 三路舵机]
    EM[Emm_V5 步进协议]
    UART[UART1/2/3/4/5]
    TFT[SPI2 TFT + GUI]
  end
  subgraph L4[硬件抽象]
    FW[ST 标准外设库 V3.5.0]
    CMSIS[CMSIS-Core CM3]
  end

  BT --> PID
  BT --> SV
  BT --> EM
  TASK --> SV
  TASK --> EM
  RC --> PID --> MK --> TB
  ENC --> RC
  HMI --> TFT
  L2 --> L3 --> L4
```

依赖方向自上而下。`logic/` 中的模块只依赖 `<stdint.h>` / `<stdbool.h>` / `<math.h>`，不引用任何 HAL 头文件，
因此可以在主机上编译并做单元测试（见 §8）。`RobotCalculate()` 与 `*PID_Calculate()` 现在只是薄适配器：
算法在 `logic/odometry.c` 与 `logic/pid.c`，适配器负责把 `my_car` 的字段传进去。

仍未解耦的是 `my_car` 全局结构体本身，以及 PWM/TB6612 输出与 Emm_V5 帧组装——
它们直接读写硬件，只能上机验证。

## 3. 控制链路

### 3.1 轮速 → 底盘速度

TIM6 每个周期读取四个编码器计数并清零：

```
Encoder_FR = +TIM4_cnt
Encoder_FL = -TIM5_cnt   // 左侧安装方向相反，取负
Encoder_BR = +TIM2_cnt
Encoder_BL = +TIM3_cnt
```

`speed_translation()` 按 `ENCODER_ACCURACY = 53760`、`ENCODER_TIME_S = 0.01` 把计数换算成
"每控制周期的转速值"（未标定为 m/s）。`RobotCalculate()` 调用 `logic/odometry.c` 的 `odometry_step()`：
把 `(fl - fr)/2` 与 `(fr + br)/2` 投影到车体系，再按当前偏航角旋转到世界系，
累加到 `now_x / now_y`。自转项 `w·(L+W)` 在两个配对和里互相抵消，所以只用三个轮子也是精确的；
第四个轮子（BL）不参与计算，这是原实现的写法，已由测试固定。

### 3.2 逆运动学

`mecanum()` 是 `logic/mecanum.c:mecanum_solve()` 的适配器，`HALF_LENGTH = 10 cm`、`HALF_WIDTH = 11 cm`：

```
FR = v_y - v_x + w·(L+W)
FL = v_y + v_x + w·(L+W)
BL = v_y - v_x - w·(L+W)
BR = v_y + v_x - w·(L+W)
```

四轮目标速度送入各自增量式 PID，输出经限幅（`motorXX_MAX = 5999`）后由
`mortor_TB6612Set()` 换算为正反转方向线 + PWM 占空比。`stop_flag == 1` 时输出强制为 0 并拉高全部
方向线做电磁刹车。

### 3.3 两种行驶模式

| 模式 | 触发 | 行为 |
|------|------|------|
| 速度直控（`bt_drive_mode = 1`） | 上电默认 / 自动任务结束 | `v_x/v_y/w` 直接取蓝牙指令给出的期望值 |
| 位置闭环（`bt_drive_mode = 0`） | 由位置/航向控制需求进入 | 航向 PID 输出 `w`，位置 PID 输出 `v_x/v_y`，并按 `target_yaw` 的 0/90/-90/180° 做坐标旋转 |

`target_yaw` 分支里的旋转矩阵把"车体系期望速度"映射到"世界系速度"，用于斜向平移时保持姿态。

### 3.4 PID 参数

| 控制器 | Kp | Ki | Kd | 输出限幅 |
|--------|----|----|----|----------|
| 航向 `yaw_pid` | 0.06 | 0.001 | 0.05 | ±3 |
| 位置 X `position_pid_x` | 0.8 | 0 | 0 | ±40 |
| 位置 Y `position_pid_y` | 0.8 | 0 | 0 | ±40 |
| 四轮速度 `motor_n.s_pid` | 见 `Motor_parameter_Init()` | | | ±5999 |

速度环为增量式（`IncrementalPID_Calculate`），位置环与航向环为位置式（`PositionPID_Calculate`）。

## 4. 自动取放状态机

状态变量 `flag_do_task`，由 TIM7（10 Hz）推进，1 个 tick = 100 ms。

```mermaid
stateDiagram-v2
  [*] --> Idle
  state Idle {
    -100
  }
  state 正向取放 {
    -4: 升降台下降 5000
    -3: 爪子闭合
    -2: 升降台上升 5000
    -1: 云台转到目标位
    0: 升降台下降 3000
    1: 爪子释放
    2: 载物盘转下一工位
    3: 升降台抬升 3000 + 云台回 70
    4: 收尾
  }
  state 反向取放 {
    -11: 载物盘转下一工位
    -10: 云台转到目标位
    -9: 升降台下降
    -8: 爪子闭合
    -7: 升降台上升 3000
    -6: 云台回 70
    -5: 升降台下降 5000
  }
  Idle --> -4: m / t / y
  Idle --> -11: 3 / 4 / 5
  -4 --> -3 --> -2 --> -1 --> 0 --> 1 --> 2 --> 3 --> 4
  4 --> Idle
  -11 --> -10 --> -9 --> -8 --> -7 --> -6 --> -5 --> 4
```

每一步的等待时间（tick 数）直接写在 `TIM7_IRQHandler` 里，属于开环定时：

| 步骤 | 等待 | 依据 |
|------|------|------|
| 升降台定距移动 | 10 tick = 1.0 s | 5000 步 @ 速度 500/加速度 0 |
| 云台平滑到预设位 | 25 tick = 2.5 s | 10 单位/tick 的插值速率 |
| 载物盘换工位 | 20 tick = 2.0 s | 5 单位/tick 的插值速率 |
| 爪子开合 | 10 tick = 1.0 s | 2 单位/tick 的插值速率 |

`0` 指令随时把 `flag_do_task` 置回 `-100`，实现全局急停。

## 5. 舵机平滑

三路舵机在 TIM7 中向目标值线性逼近，避免 STEP 式跳变引起电源跌落。插值由 `logic/servo_slew.c`
完成，夹爪在插值后额外夹到 `[clip_loosen, clip_hold]`。

| 舵机 | 通道 | 目标变量 | 每 tick 步长 | 范围 |
|------|------|----------|--------------|------|
| 爪子 | TIM1_CH1 (PA8) | `bt_clip_target` | 2 | `Servo_clip_loosen` ~ `Servo_clip_hold` |
| 载物盘 | TIM1_CH2 (PA9) | `bt_platform_target` | 5 | 三工位 0 / 135 / 270 |
| 云台 | TIM1_CH4 (PA11) | `Servo_turntable_target` | 10 | `Servo_turntable_front` ~ `Servo_turntable_behind` |

脉宽换算：`CCR = Angle * 2000 / 270 + 500`（500–2500 µs @ 50 Hz）。

## 6. 步进升降台

`Emm_V5_*` 是 Emm_V5 闭环步进驱动器的串口协议封装（USART2，115200）：

| 用法 | 函数 | 场景 |
|------|------|------|
| 连续升降 | `Emm_V5_Vel_Control(USART2, 1, dir, 200, 0, 0)` | 手动 `u`/`n`，松手即停 |
| 定距移动 | `Emm_V5_Pos_Control(USART2, 1, dir, 500, 0, steps, false, false)` | 自动任务 |
| 立即停止 | `Emm_V5_Stop_Now()` | 松手、超时、急停 |
| 零点重置 | `Reset_CurPos_To_Zero` + `Reset_Clog_Pro` + `En_Control` | `6` 指令，卡在限位时使用 |

每次速度模式指令后 `uart2_str_T_count` 会被设为应答帧长度，用于串口接收端的帧同步。

## 7. 数据流小结

```
蓝牙字节 → BT_ApplyCommand → (期望 v/w + 舵机/步进目标)
                                   │
TIM6 100 Hz: 编码器 → 轮速 → 底盘速度 → PID/逆解 → PWM/TB6612
TIM7  10 Hz: 心跳 / 超时 / 舵机插值 / 自动任务 → 舵机 / 步进
SPI2  主循环: my_car 全局状态 → TFT 状态页
```

## 8. 测试策略

纯逻辑放进 `logic/`，用主机编译器测试，不依赖 Keil 或 ARM 工具链：

```
make test        # 等价于 make -C tests/host
```

| 模块 | 覆盖方式 |
|------|----------|
| `mecanum_solve` / `mecanum_forward` | 前进/平移/自转的符号关系、组合指令、线性叠加、正逆解往返 |
| `bt_decode` | 大小写语义、hold/no-hold 两种模式、数字与符号、NUL |
| `servo_slew` | 与原始三段实现**穷举对拍**（0..300 × 全部预设目标 × 6 种步长） |
| `link_monitor` | 边界值（等于超时不触发）与 32 位计数器回绕 |
| `wit_feed` | 完整帧解析、伪帧头重同步、负角度符号扩展 |
| `qr_feed` | 正常帧、分隔符错误、非数字、坏帧后重同步 |
| `incremental_pid_step` / `position_pid_step` | 逐步手算对拍、输出与积分饱和、积分死区门控 |
| `odometry_step` | 平移/横移的配对关系、自转项抵消、90° 旋转、角度归一化 |
| 闭环仿真 | 指令 → 逆解 → 四路增量 PID → 一阶电机模型 → 正解，验证收敛回原指令 |

当前约 13000 条断言。`servo_slew` 有一处**有意偏差**：原实现的上升分支不封顶，
当距离目标恰好 1 个计数且步长 ≥ 2 时会永久抖动（149 → 151 → 149 …）；新实现停在目标位。
该偏差在测试中显式固定，避免被无意改回。

闭环仿真用的是一阶电机模型（`speed += 0.05 * (0.05 * PWM - speed)`），只说明控制律收敛，
不代表真实电机参数；真机仍需整定。

