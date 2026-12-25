# 2026-12-25 ｜ chassis ｜ 六轮底盘移植与调试接口

| 项目 | 内容 |
| --- | --- |
| 记录人 | Codex，依据当前工程整理移植内容，复核源码、构建与 PC 测试 |
| 关联工程 | [MC02 底盘工程](../chassis/) · [项目架构](../README.md) · [调试步骤](../chassis/EmberProbe调试.md) |
| 当前进度 | 已通过离线验证，待实车验证 |

## 为什么改

2026 英雄采用大疆 C 型板和四角麦轮。2027 重装改用达妙 MC02，保留四角麦轮，在底盘中部增加两台沿前后方向主动滚动的全向轮。第一阶段需要单轮确认安装方向，并在无遥控器的条件下验证六轮速度分配。

## 本阶段完成了什么

| 位置 | 改动与依据 |
| --- | --- |
| [工程构建清单](../chassis/RM2027-LFCore/RM2027-LFCore.mk) | 底盘工程单独构建，复用 LFCore 的 CAN、MotorBase、DjiMotor 和 PID，保留其余库供后续接入 |
| [轮组配置](../chassis/RM2027-LFCore/4_Application/Chassis/chassis_config.hpp) | 按机械模型填写麦轮轴距 407 mm、轮距 383 mm、中轮轮距 383 mm、中轮轴线后移 6.8 mm。麦轮和全向轮直径分别为 157.76 mm、152.4 mm |
| [总线接入](../chassis/RM2027-LFCore/4_Application/Chassis/chassis_bus.cpp) | 按已确认的接线，六台 M3508 共用 CAN1。ID 1～4 沿用英雄轮序，5 左中、6 右中。一个控制任务发送两组电流 |
| [运动分解和速度环](../chassis/RM2027-LFCore/4_Application/Chassis/chassis_controller.cpp) | 按轮径和实际传动匹配轮缘速度。麦轮的转子与轮轴转速比为 3591/187，全向轮为 268/17。中轮直行系数约 0.849814，旋转系数约 0.411999。每轮独立计算 PID |
| [调试输入](../chassis/RM2027-LFCore/4_Application/Chassis/wheel_debug.cpp) | DAP-LINK 通过 EmberProbe 提交单轮或整车指令，USB CDC 备用。切换模式先停车，新序号提交一次，命令超时后退出闭环 |
| [项目文档](../README.md) | 补充整体架构、源码入口、调试路径和[多人研发日志](../研发日志.md) |

## 验证记录

在项目根目录执行 `.\chassis\build.cmd 1 test`，使用 [PC 测试程序](../chassis/tests/test_wheels.cpp) 模拟时钟、任务与 CAN 收发，运行工程中的运动分解、速度控制和电机驱动代码。

| 验证环节 | 本次结果 |
| --- | --- |
| PC 测试 | 8 组全部通过。覆盖电机注册与总线隔离、传动比、运动叠加、两组电流、掉线与故障、DAP 单轮、DAP 整车及 USB 切换 |
| 固件编译 | CAN1 构建通过。输出 `WHU_2027_Heavy_Chassis_CAN1.elf`、HEX 与 BIN。BIN 为 50,376 字节 |
| 调试符号 | 本机 EmberProbe 0.9.6 的 ELF 解析器已识别 `g_wheel_cmd` 的 7 个 32 位字段和 `g_wheel_status` 的六轮数组 |
| 烧录 | 本次未烧录 |
| 架空实测 | 未测。CAN1 接线由队员确认，尚无六轮在线及轮向实测记录 |
| 落地实测 | 未测。未验证带载轮速、功率和底盘运动表现 |

便于比对本次构建，CAN1 BIN 的 SHA-256 为 `a2a9ab9519d5ad3f27ede18e324d7234ddabd237354cc60763453d7c879d1ada`。

## 后续交接

- [ ] 核对 DAP-LINK 通信和 CAN1 反馈，记录 `tick_ms`、`feedback.online`、`bus_off`、`rx_lost` 与 `tx_failed`。六轮全部在线时掩码应为 `0x3F`。
- [ ] 固定并架空底盘，逐轮确认轮位和正方向。当前安装符号按 ID 顺序为 `−、+、+、−、+、−`，尤其需要确认 5、6 号轮的镜像安装假设。
- [ ] 在轮向正确后，对照前进、横移、旋转三组输入记录目标转速和反馈。前进分量 300 RPM 时，四角目标为 300 RPM，中轮目标为 255 RPM。
- [ ] 根据左右中轮与四角麦轮的波形分别评估速度环。中轮当前沿用麦轮增益，参数变动时保留原值、测试条件和波形。
- [ ] 核对超时退出、手动停车和切换模式后的使能状态。后续接入其他 CAN 设备前，检查 `0x205`、`0x206` 和 `0x1FF` 的占用情况。
