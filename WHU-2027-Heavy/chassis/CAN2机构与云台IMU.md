# MC02 拨弹盘、Yaw 和 Pitch

默认构建在底盘板上每 2 ms 执行一次 [机构控制](./RM2027-LFCore/4_Application/Chassis/mechanism_control.cpp)。六轮仍接 CAN1，三台新增电机独占 CAN2，板间数据走 CAN3。**默认版每次上电或复位都会自动锁位一次。** 位置保持需要两轴有效反馈、控制任务运行及电机供电。拨弹盘上电停机。

## 上电时序

1. 上电后 `g_mechanism_status.boot_hold_pending=1`，等待 Yaw、Pitch 同时在线。此时不向两轴发送指令，无需拨盘反馈、遥控器或板间 IMU。
2. 两轴首次同时有效且没有停车请求时，进入 `mode=1`，记录当时各自的编码器位置作为固定目标。先上线的轴也以这一刻为准。此后 `boot_hold_pending=0`。锁位可能输出电机电压，无需回机械零点。
3. 系统丢弃锁位前缓存的姿态和不完整的帧组。收到锁位后的第一组完整 IMU 数据才转到 `mode=2`，从当前姿态开始稳定。没有新姿态就保持 `mode=1`。
4. VT13 的 0 档、USB STOP 和故障停车优先，包括上电等待期间。停车会取消本次自动锁位。清除原因后，若需再次使能，在允许机构工作的状态下将 `gimbal_enable` 置 0，等 `gimbal_ready=1` 后再置 1。仅恢复电机反馈不会自动重启。

## 先核对 CAN2 电机

**ID 和方向尚未确认时，请先使用 [CAN2 只读固件](./build/can2_monitor/WHU_2027_Heavy_Chassis_CAN2_Monitor.elf)。** 该版本对 CAN2 只收反馈，不下发任何电机组帧，即使写使能也不动作。CAN1 六轮仍按原逻辑运行。默认 `build.cmd` 和 VS Code 构建的是自动锁位版。使用工程工具链在 `chassis` 目录生成只读版可执行以下命令。

```powershell
./build.cmd monitor test
# 或：make test CAN2_MONITOR_ONLY=1 && make board-chassis -j8 CAN2_MONITOR_ONLY=1
```

MC02 的 CAN2 使用 PB5 RX、PB6 TX，经典 CAN 1 Mbit/s。按以下暂定接线，在 EmberProbe 只读观察 `g_mechanism_scan`。下标为反馈 ID 减 `0x201`，每项提供 `frames`、`last_ms`、`encoder` 和原始 `rpm`。

| 机构 | 暂定电机 ID | CAN2 反馈 | 观察下标 | 控制帧与槽位 |
| --- | --- | --- | --- | --- |
| 拨弹盘 M3508 | 1 | `0x201` | 0 | `0x200` 第 1 槽，电流 |
| Yaw GM6020 | 2 | `0x206` | 5 | `0x1FF` 第 2 槽，电压 |
| Pitch GM6020 | 3 | `0x207` | 6 | `0x1FF` 第 3 槽，电压 |

计数增长只能说明该 ID 正在发帧。两台 GM6020 的型号相同，需要结合实物拨码或逐台隔离核对轴名。切换接线前断开动力。CAN1 上的同名帧独立处理。保持机构空载、俯仰有支撑、可随时断电，在确认 ID、工作模式、机械方向及行程前不要使能。未确认时不要借非零输出猜测轴名。

实际 ID、方向和减速比在 [mechanism_config.hpp](./RM2027-LFCore/4_Application/Chassis/mechanism_config.hpp) 集中修改。暂按三台方向均为 +1、M3508 原装减速箱 3591/187、两台 GM6020 直驱电压模式。当前两组命令帧支持各型号 ID 1～4。若编译板间 CAN2 备选版，机构功能关闭，`g_mechanism_status.can=0`，不会自动换口。

## 云台板需要发送的帧

CAN3 使用经典 CAN 1 Mbit/s、标准数据帧、DLC 8。以下字节从 0 起计。前三项取同一次姿态采样，云台每 4 ms 按表中顺序连续发送一组，首尾到达间隔不超过 2 ms。姿态无效时停止发送，不能循环发送最后一组旧值。

| ID | 字节 0～3 | 字节 4～7 | 用途 |
| --- | --- | --- | --- |
| `0x02` | 英雄的 wz_set，忽略 | Yaw 角，°，允许连续多圈 | 沿用 26 英雄跟随模式 |
| `0x04` | Yaw 轴角速度，rad/s | 忽略 | 沿用 26 英雄跟随模式 |
| `0x302` | Pitch 角，° | Pitch 轴角速度，rad/s | 重装新增 |
| `0x301` | 按 [yaw_link.h](./RM2027-LFCore/4_Application/Chassis/yaw_link.h) 打包 | 有效标志与递增序号 | 保留[车头相对角](./云台跟随.md)，只给六轮跟随 |

前三帧用小端 32 位 IEEE 754 浮点数。角速度需投影到对应转轴，正方向与角度增大方向一致。`0x301` 仍使用大端定点协议。单独发送 IMU 帧不会使六轮跟随生效。英雄反馈帧没有采样序号，接收端只能判断帧的到达时间，无法识别按时重发的冻结数据。

两板共用 [imu_link.h](../shared/imu_link.h)。云台端的 [BoardLink_Task](../gimbal/RM2027-LFCore/4_Application/Gimbal/app_gimbal.cpp) 已接入发送逻辑，并与 MiniPC 分帧错开发送。下方只展示 IMU 帧的打包顺序。

```cpp
#include "imu_link.h"
#include "bsp_can.h"

bool sendGimbalImu(FDCAN_HandleTypeDef* bus, float yaw_deg, float yaw_rad_s,
                   float pitch_deg, float pitch_rad_s)
{
    uint8_t a[8], w[8], p[8];
    heavy_imu_pack(a, w, p, yaw_deg, yaw_rad_s, pitch_deg, pitch_rad_s);
    return bspFdcanSend(bus, HEAVY_YAW_ANGLE_ID, a, 8)
        && bspFdcanSend(bus, HEAVY_YAW_RATE_ID, w, 8)
        && bspFdcanSend(bus, HEAVY_PITCH_IMU_ID, p, 8);
}
```

## 控制状态与保护

保持 `g_wheel_cmd.mode=3`。新增指令位于 `g_mechanism_cmd`，状态位于 `g_mechanism_status`。默认版 `gimbal_enable` 上电为 1，`feeder_seq` 为 0。0 档、遥控坏帧、已接入的遥控失联、USB STOP 和切换轮组调试模式会撤销机构输出。故障消失后需要先让相应使能量回 0，待任务重新接受命令。暂停 CPU 会暂停保护计时。

| 字段 | 行为 |
| --- | --- |
| `feedback.feeder / yaw / pitch` | 每台电机提供在线状态、帧龄、温度、编码器、转子 RPM、相对首帧的输出轴累计角及角速度 |
| `imu.valid / frames / errors / age_ms` | 分别为姿态有效标志、完整组数、拒绝计数和最新一组首帧的年龄 |
| `gimbal_ready`、`gimbal_enable` | 自动锁位无需写入。`gimbal_enable=0` 取消等待或撤销输出。`gimbal_ready=1` 表示已接受 0，可以重新提交。实际状态以 `mode` 和 `gimbal_state` 为准 |
| `mode=0` | 两轴未使能，或已因故障停机。查看 `gimbal_state` |
| `mode=1` | 编码器锁位。首次上电锁位、手动使能时无 IMU、完整帧组超时 50 ms、数据非法或 CAN3 故障时，锁定切换瞬间的两轴编码器位置。后续保持这一目标，不随扰动重置 |
| `mode=2` | IMU 稳定。切入时以当前姿态为目标，清除旧积分。正常 VT13 跟随已使能且右杆先回中后，ch0 调 Yaw、ch1 调 Pitch。右杆死区 ±200。右杆不改变六轮的平移或跟随算法 |
| `yaw / pitch` | `target_deg` 在锁位模式是本地累计角，在 IMU 模式是姿态角。另外提供角误差、速度目标和电压指令 |
| `yaw_relative_deg` | 云台相对车头的 yaw 偏角（+ 为逆时针）= `feedback.yaw.travel_deg − g_yaw_forward_deg`，经 ±180° 归一化。`g_yaw_forward_deg` 是实测后填入的"云台正对车头"编码器累计角，默认 0；底盘跟随云台时用它做 PID 输入 |
| `feeder_cdeg / feeder_seq` | 空载相对角测试，默认 18000 对应 M3508 减速箱输出轴正转 180°。允许非零位移 ±180° 以内。仅响应一次 0→1，回 0 可中止，保持 1 不会重复动作。上电不运行拨盘 |

GM6020 行程保护为相对使能位置 ±30°（`kGimbalTravelLimitDeg`，使能瞬间捕获），超出即判 `MotorFault` 并停两轴，需显式 0→1 重新使能；目标角速度 ±20°/s，电压指令 ±1000。该范围只限制相对行程，无法识别机械端点。注意此"使能位置"仅用于行程保护，不是"云台正对车头"的参考（后者是 `g_yaw_forward_deg`）。拨盘单格定位限速 ±`g_feeder_slot_rpm`（默认 2000 转子 RPM）。电机反馈超过 10 ms、过温或 C620 报错会停止对应控制。任一 GM6020 异常会同时释放两轴。CAN2 故障撤销三台输出，驱动尽力发送零帧。总线已断时无法保证指令到达。

## 云台板 5V 供电使能

云台板的 5V 由底盘板 **PE9 / TIM1_CH1** 控制：PWM1 模式沿用 50 Hz 时基，`CCR1 = 0` 输出 0 V，`CCR1 = ARR+1 = 20000` 输出恒定高电平（100% 占空比）。上电时先把比较值清零再启动通道，避免毛刺。

判定"云台已接上"用云台板发来的姿态帧：`g_mechanism_status.imu.frames` 每增加 1（一组完整 0x002/0x004/0x302，且不是上电锁位丢弃的那一组）就刷新时间戳并上电；超过 `kHeadPowerHoldMs = 500 ms` 没有新姿态组就断开 5V。状态写在 `g_mechanism_status.head_power`（bool），实际写比较寄存器的是舵机 10 ms 任务（[app_servo.cpp](./RM2027-LFCore/4_Application/Servo/app_servo.cpp)）调用 [dvc_head_power.cpp](./RM2027-LFCore/2_Device/HeadPower/dvc_head_power.cpp)。调试可写 `g_head_power_force`（`int8`，−1 自动、0 强制关、1 强制开）。

## 拨弹盘单槽与在线调参

拨盘有 8 个等分槽，每槽为 45°。22 齿小齿轮带动 88 齿大齿轮，因此单槽对应 M3508 减速箱输出轴 180°。外啮合使两轴转向相反，实物正方向待核对。按 P19 原装减速比 3591/187，转子单步约为 3456.58°。代码使用累计角度，不把 180° 归一化为 −180°。每次以当时反馈为起点，不重复乘外部齿比。

上电后拨盘只预置目标。已确认电机 ID、机械间隙和方向，且机构空载、其他轴有支撑后，才能做实机调试。电流输出按 DJI 满量程（±16384）。单槽理论匀速用时约 2.88 s，实际用时取决于加减速和负载。

| EmberProbe 变量 | 含义 |
| --- | --- |
| `g_feeder_pid.position.kp / ki / kd` | 位置环暂存参数，默认 8、0、4 |
| `g_feeder_pid.speed.kp / ki / kd` | 速度环暂存参数，默认 25、0、3 |
| `g_mechanism_status.feeder_pid` | 最近一次被接受的参数快照，沿用 26 英雄的逐拍表示 |
| `g_mechanism_status.feeder_start_deg / feeder_target_deg / feeder_error_deg` | 减速箱输出轴起点、累计目标角、跟踪误差，单位为度 |
| `g_mechanism_status.feedback.feeder.travel_deg / rpm` | 持续更新的减速箱输出轴累计角与转子转速，停机后也可检查回弹 |
| `g_mechanism_status.feeder_target_rpm / feeder_current` | 位置环输出的转子目标 RPM 和速度环电流指令 |
| `g_mechanism_status.feeder_state / feeder_done / feeder_elapsed_ms` | 动作状态、是否稳定到位、本次用时 |

调参只写入 `g_feeder_pid`，两环参数在下一次单步开始时一起读取。当前动作使用启动时的快照。探针可在不重烧固件的情况下更新参数，复位后恢复编译默认值。初调输入范围为 0 < Kp ≤ 100、0 ≤ Ki ≤ 1、0 ≤ Kd ≤ 20，非法值会拒绝本次请求。若启用积分，积分限幅设为各环输出上限的 20%。

当输出轴误差绝对值不超过 0.5°、转子转速绝对值不超过 10 RPM，持续 60 ms 后撤销输出并标记 `feeder_done=1`。该标志在序号回 0 后清除。单次位移不超过 10° 时沿用 1 s 超时，较大位移采用 5 s 超时。每 400 ms 检查一次进展，若剩余误差大于 1° 且缩小不足 0.5°，按 `MotorFault` 停机。超时、手动停车或故障均不标记为到位。

## VT13 扳机控制拨弹盘

VT13 扳机键位于帧偏移 76 位（`bytes_[9]` bit4，1 为按下）。正常跟随（`mode=3`）且遥控有效时，每按一次扳机 `feeder_trigger_count` 加 1，奇偶作为开关：奇数开、偶数关。开启后按位置环逐格走位，每格正方向 `kFeederStepCdeg`（输出轴 180° = 拨盘 45°，8 格一圈）：走到目标后停留 `kFeederSlotPauseMs=100 ms` 再自动走下一格，位置环限速 `g_feeder_slot_rpm`（`int32`，默认 `kFeederSlotRpm=2000` 转子 RPM，可在 EmberProbe 中实时写入，限幅 ±8000），速度环按 DJI M3508 满量程（±16384，约 ±20 A）饱和。

- 单格到位判据：输出轴误差 ≤ 0.5° 且转子 |rpm| ≤ `kFeederSlotStopRpm=60` 持续 60 ms；进入容差后位置环目标置 0（不再顶着追静差），否则静摩擦会让转速在 ±20 RPM 抖动、判据永不成立。单格移动超过 `kFeederSlotTimeoutMs=2000 ms` 判 `Timeout`。
- 关闭扳机不中途停车：走完当前这一格后进入保持（位置环继续锁住目标），再按一次扳机从保持位置继续走下一格。要中途停下请切 0 档 / 松开遥控 / USB STOP，这些会直接撤销输出并清零计数。
- 堵转保护：每格启动宽限 `kFeederStallGraceMs=200 ms`，之后若 |rpm| < 30 且电流指令 ≥ 4000（约 4.9 A）持续 `kFeederStallMs=300 ms`，按 `MotorFault` 停机并自动关掉扳机（计数清零），需再按一次扳机才重新起转。
- 观察 `g_mechanism_status.feeder_trigger_count` / `feeder_trigger_on`、`feeder_slot_count`（本次已完成的格数）、`feeder_holding`（保持中）、`feeder_stalled` / `feeder_stall_count`（堵转）以及 `feeder_target_deg` / `feeder_error_deg`。
- 0 档、失联、故障或切换模式会停车并清零计数，需重新按扳机；`feeder_seq != 0` 的手动位置测试优先，同时清零扳机计数。

## 26 英雄和 LFCore 的核对结果

- 26 英雄 RMUC 底盘端 `application/shoot.c` 的正常分支用转子累计角度做外环、转子 RPM 做内环。原 PID 分别为 (8, 0, 4) 和 (25, 0, 3)。重装接口使用输出轴角，先按减速比换算。英雄按 1 ms 逐拍差分，LFCore 的 D 项除以 dt，因此两个 D 系数按秒换算为 0.004、0.003。
- 英雄底盘端 `application/gimbal_task.c` 跟随分支使用普通 Yaw 环，外环 (1, 0.001, −5)，速度环 (5000, 0, 0)。英雄云台端本地 Pitch 在该模式使用上组参数 (1.1, 0, −1) 和 (2000, 0, 0)。外环微分项直接采用角速度。重装按 2 ms 累积 Yaw 积分，加入初调限幅，未移植旋转前馈。机械方向、负载、重力补偿和增益尚待实测。
- 英雄云台端 `application/CAN_receive.c` 的 `0x03` 还传 Yaw 目标，`0x09/0x11` 是另一套 Yaw 通路。重装 VT13 接在底盘板，目标由本地生成，未混用这些帧。英雄原版没有下发本任务所需的 Pitch 反馈。
- LFCore 有 `ImuState` 和串口通信封装。哨兵模板 `Board_link` 中带 IMU 的载荷方向为底盘到云台。当前重装原有 `0x301` 只有相对角。三帧姿态接收见 [imu_receiver.cpp](./RM2027-LFCore/4_Application/Chassis/imu_receiver.cpp)。
