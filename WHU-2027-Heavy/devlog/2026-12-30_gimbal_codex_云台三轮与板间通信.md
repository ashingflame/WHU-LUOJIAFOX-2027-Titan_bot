# 2026-12-30 ｜ gimbal ｜ MC02 云台板与 CAN3 通信

| 项目 | 内容 |
| --- | --- |
| 作者与分工 | Codex，原始框架复制、云台应用接入、底盘通信与离线验证 |
| 当前进度 | PC 测试与固件编译已通过，尚未烧录或接车 |

## 改动

- 从本地哨兵仓库的 RM2027-LFTemplate 整体复制 344 个文件，改动前逐个 SHA-256 比对一致。保留 CubeMX、Core.mk 和原始任务入口。云台应用在 [4_Application/Gimbal](../gimbal/RM2027-LFCore/4_Application/Gimbal/)。
- 使用原有 INS_Task 和 BMI088。加上芯片 ID、SPI、静止校准和姿态时效检查，避免沿用上一次读数。原模板 CAN3 的 FD BRS 配置改成与底盘匹配的经典 CAN，已同步到主 IOC。
- 参考 26 英雄 RMUC 的 USB SP 帧和 CAN Yaw 字段。新增重装 Pitch、MiniPC 分帧、独立三路命令。底盘收包后只发布 MiniPC 状态。姿态配对窗口从 10 ms 改到 2 ms，防止相邻 4 ms 组拼接。
- 云台 CAN1 暂按三台 M3508，ID 1、2、3。方向和转速上限未知，默认不发送电流。协议与未决项见[云台工程说明](../gimbal/README.md)。

## 验证

| 环节 | 结果 |
| --- | --- |
| 云台 `build.cmd test` | 6 组通过，包括 SP 样本、分帧错误、姿态与底盘解码、无输出配置和模拟电机故障 |
| 云台原生构建 | `make board-gimbal` 通过。空目录复编 BIN 与默认产物一致，ELF 确认 INS、MiniPC、BoardLink、Shoot 四个任务均为强定义 |
| 底盘回归 | 默认 CAN3 版 40 组、CAN2 备选版 25 组、CAN2 只读版 25 组通过。三个目标均已编译 |
| 实机 | 未烧录、未连接硬件、未转动电机。轴向、零位、双板收发、MiniPC 实际数据与速度环尚待确认 |

当前没有独立的车头相对角源，未发送 0x301。未分配遥控器按键，未将 MiniPC 命令接入执行机构。
