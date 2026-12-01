# Changelog

格式参考 [Keep a Changelog](https://keepachangelog.com/zh-CN/1.1.0/)。

## [Unreleased]

### Added
- GCC 构建路径：`Makefile` + `platform/startup_stm32f103ze.s` + `STM32F103ZE_FLASH.ld`，
  一条 `make` 产出 `TOUCH.elf / .hex / .bin` 并打印 Flash/RAM 占用。
- GitHub Actions：`build.yml` 每次 push/PR 编译并上传固件 artifact，同时跑主机端单元测试；
  `release.yml` 在推送 `v*` 标签时自动发布 Release。
- 文档体系：`docs/ARCHITECTURE.md`（运行模型、控制链、状态机、测试策略）、
  `docs/PROTOCOL.md`（蓝牙 / 陀螺仪 / 扫码 / 步进四类链路）、`docs/HARDWARE.md`（BOM 与引脚表）。
- `.gitignore`，覆盖 Keil、EIDE 与 GCC 三类构建产物。
- MIT LICENSE。
- **纯逻辑层 `logic/`**：`mecanum_solve`、`bt_decode`、`servo_slew`、`link_monitor`、
  `wit_feed`、`qr_feed`，全部不依赖 HAL，固件与主机测试共用同一份实现。
- **主机端单元测试 `tests/host/`**：约 13000 条断言，`make test` 即可运行；
  舵机插值与原实现穷举对拍。
- **控制律进入 `logic/`**：`incremental_pid_step` / `position_pid_step`（`logic/pid.c`）与
  里程计 `odometry_step`（`logic/odometry.c`，来自 `RobotCalculate()` 的逐行移植），
  固件中的 `*PID_Calculate()` 与 `RobotCalculate()` 降为薄适配器。
- **整条控制链的闭环仿真测试**：指令 → 逆解 → 四路增量 PID → 一阶电机模型 → 正解，
  用固件自身的 Kp/Ki/Kd 验证收敛，并检查不发散。

### Fixed
- `USER/main.c` 第 354 行存在一段残缺字节（既非注释也非代码），任何编译器都无法通过；
  已删除该行。这是仓库此前无法从源码直接构建的原因之一。

### Changed
- 工作区体积从约 46 MB 降至约 2.8 MB：移除 `OBJ/` 编译产物（31 MB）、`PROJECT/.cmsis` 缓存、
  `TOUCH.uvguix.*` / `uvgui.*` 个人配置、`TOUCH.map/htm/lst`、`.0000` 备份与零散 `.o` 文件。
  注意 git 历史仍保留旧对象，已有克隆的体积不变；新克隆建议 `--depth 1`。
- README 重写为双语，补充系统框图、控制参数、已知限制与 Roadmap。
- 源码注释统一为 UTF-8：逐行检测后转换，双重误转的注释做可逆修复；
  `font.h` 保持 GBK（其 `Index` 字段用 GBK 双字节字面量作字库键）。转换前后
  固件二进制 md5 一致，证明只动了注释。
- `mecanum()`、`BT_ApplyCommand()` 的大小写归一、TIM7 的舵机插值、心跳/超时判定、
  USART3 帧解析、UART5 扫码解析改为调用 `logic/` 中的纯函数。
- `Position_PID` / `Incremental_PID` 改为 `logic/pid.h` 中类型的别名，`my_car` 字段与所有调用点不变。
- GCC 目标文件改为保留目录结构（`build/logic/pid.o`），避免 `HARDWARE/PID.c` 与 `logic/pid.c`
  在大小写不敏感的文件系统上撞名。

### Known issues
- `1` / `2` 速度档在协议文档中缺失实现，已从 README 移除并在 §8 说明。
- PA15（TIM2 编码器 / KEY4）与 PA9（USART1_TX / 舵机）存在引脚复用冲突，已在文档标注。
- `servo_slew` 与原实现有一处有意偏差：原上升分支不封顶，1 个计数差且步长 ≥ 2 时
  会无限抖动；新实现停在目标位。测试中已显式固定该差异。
- 约 70 行注释在更早的一次有损转码中丢失过字节，仍显示为乱码，无法自动还原。
- 扫码帧解析改为严格校验：六个字符必须全为数字，否则整帧丢弃（原实现用 `atoi`
  会部分解析）。该路径仅在 `BT_USE_UART5 = 0` 时启用。

## 历史提交（工程开发阶段）

| 提交 | 内容 |
|------|------|
| 完整版 | PID 闭环、升降台、机械臂、两套自动取放流程、TFT 监控 |
| 修复已有bug | 蓝牙大小写语义、超时保护、舵机平滑 |
| 基本功能完整 | 四轮麦轮 + 蓝牙遥控基线 |
| 摄像头未完成版 | 视觉模块探索（未合入主线） |
| 四驱初代 | 初版四驱底盘 |
| Readme 最新版 / Readme更新 | 指令表文档 |
| 三轮跑通版 | 三轮底盘验证 |
| 遥控版 | 最早期蓝牙遥控 |
