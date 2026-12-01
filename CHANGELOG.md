# Changelog

格式参考 [Keep a Changelog](https://keepachangelog.com/zh-CN/1.1.0/)。

## [Unreleased]

### Added
- GCC 构建路径：`Makefile` + `platform/startup_stm32f103ze.s` + `STM32F103ZE_FLASH.ld`，
  一条 `make` 产出 `TOUCH.elf / .hex / .bin` 并打印 Flash/RAM 占用。
- GitHub Actions：`build.yml` 每次 push/PR 编译并上传固件 artifact；
  `release.yml` 在推送 `v*` 标签时自动发布 Release。
- 文档体系：`docs/ARCHITECTURE.md`（运行模型、控制链、状态机）、
  `docs/PROTOCOL.md`（蓝牙 / 陀螺仪 / 扫码 / 步进四类链路）、`docs/HARDWARE.md`（BOM 与引脚表）。
- `.gitignore`，覆盖 Keil、EIDE 与 GCC 三类构建产物。
- MIT LICENSE。

### Fixed
- `USER/main.c` 第 354 行存在一段残缺字节（既非注释也非代码），任何编译器都无法通过；
  已删除该行。这是仓库此前无法从源码直接构建的原因之一。

### Changed
- 工作区体积从约 46 MB 降至约 2.8 MB：移除 `OBJ/` 编译产物（31 MB）、`PROJECT/.cmsis` 缓存、
  `TOUCH.uvguix.*` / `uvgui.*` 个人配置、`TOUCH.map/htm/lst`、`.0000` 备份与零散 `.o` 文件。
  注意 git 历史仍保留旧对象，已有克隆的体积不变；新克隆建议 `--depth 1`。
- README 重写为双语，补充系统框图、控制参数、已知限制与 Roadmap。

### Known issues
- `1` / `2` 速度档在协议文档中缺失实现，已从 README 移除并在 §8 说明。
- PA15（TIM2 编码器 / KEY4）与 PA9（USART1_TX / 舵机）存在引脚复用冲突，已在文档标注。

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
