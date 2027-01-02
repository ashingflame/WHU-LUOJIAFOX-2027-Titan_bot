# Arm · 可动跟随版（FOLLOW=1）

> 当前整车操作镜像已改为统一版 [UNIFIED.md](UNIFIED.md)；本文件描述旧 FOLLOW 独立镜像，统一版复用其中的 Follow 核心。

**这不是只读固件。** 它会上电自动预检并使能六轴；主端存在时按手柄同构跟随，主端缺失时保持当前目标。  
本说明和镜像只对应 `WHU-2027-Heavy/arm` 这棵树；工作区里另有 `WHU-2027-Heavy-Arm-API` 等副本时不要混用 ELF、符号地址或镜像。

- 镜像：`build/follow/WHU_2027_Heavy_Arm_Follow.bin`、`.hex`、`.elf`
- 构建：在 `WHU-2027-Heavy` 内运行 `make -C arm FOLLOW=1 all test`  
  需要 Arm GNU Toolchain、MSYS Make 和 MinGW g++。`arm/build.cmd` 仍只构建观察版。
- 与 `TRACE=1`、`CALIBRATION=1`、`DM_QUERY=1` 互斥，不能同时选。
- 默认观察版、独立查询版、校准版和追踪版仍然没有使能或跟随输出。本版没有改写任何电机参数、零位或减速比。

## 断续恢复修订（已包含在本次镜像）

- Hold 持续下发最后目标，即使实际位置严重落后，电机仍可能出力。不能用它代替停机或失能。本次只处理断流、映射和诊断，未增加堵转保护，不能据此判定带载安全。
- 超过 100 ms 未收到新序号就暂停跟随。重复轮询旧数据不再刷新接收年龄。**只在首次进入 Follow 时**取 `arm_zero/q_zero`；后续通信 Hold 恢复保留这个映射，不再重设零点，避免把 Hold 期间的手柄位移吃掉。源有效且静止 300 ms 后恢复：若按原映射算出的目标与当前保持目标每轴偏差不超过 0.5 rad，则允许恢复并由 max_rate 限速追齐；任一轴超过 0.5 rad 时继续 Hold，等手柄回到原映射的保持目标附近（`hand_mismatch`）再恢复。`homed` 位变化只记录 `reference_changed`，不锁存；异常跳变仍由源端 0.5 rad 阈值单独保护。
- 单独的 \`g_follow_link\` 保存 holds、resumes、references、last_hold_ms、last_reason（Reason 枚举）、source_gap_ms、max_gap_ms、late_intervals、jump_mask、hand_mismatch、reference_changed、每轴 tracking_error（目标减反馈，rad）、torque_raw、velocity_raw、home_ready、home_to_fault、home_reason、home_target[6]（固定启动姿态基准）和 source_keys。掩码最低位对应 ID1。原 g_follow 类型保持 80 个字；g_follow_link 是 39 个字。新符号只对应重新编译的程序。
- 源数据更新间隔过长只能证明接收端未及时看到新数据，不能定位到某个物理接口。详见[原始实测分析](../docs/ID1-20270101-052125/Hold.md)。

## 上电后会做什么

1. 任务启动后先等 1.5 s。期间只接收 USART10 主端帧，**不向 CAN1 发任何查询/使能帧**，但**不要求主端存在**。
2. 观察 CAN1 上六台 DM。逐台发送状态查询，要求反馈新鲜、无错误码、温度低于 60 ℃。状态 0 的轴还要求速度接近零、连续稳定 300 ms；状态 1（上一轮遗留的已使能轴）直接接管，以当前反馈位置作为保持目标，不再判故障。预检期间若 CAN1 进入 bus-off，固件在 Observe 阶段重新初始化 CAN1；重恢复只清总线状态，不会自动发使能。
3. 主端只影响跟随，不影响使能：主端帧持续推进、六轴在线、无故障位、六个角度有限且连续稳定 300 ms 时，首次进入跟随时建立双端相对基准；后续通信恢复沿用该基准，不重取零点。  
   主端缺失、在线掩码不足、出现故障位、时间戳断流或单帧跳变时，六轴保持当前目标，不锁存故障；源恢复稳定后按原映射检查偏差：小偏差自动限速追齐，大偏差要求重新对齐。`homed` 位变化只记入 `reference_changed` 遥测，不锁存。  
   **主端 `homed` 位（flags bit0）不再作为使能、保持或恢复的前提。**
4. 对状态 0 的轴依次发送 DM 使能命令并核对状态 1；上电时已经是状态 1 的轴跳过使能、直接沿用。每轴一旦确认使能（或被接管），就立即用 MIT 帧保持到该轴当时的反馈位置；使能过程中间穿插 MIT，不等六轴全开后才开始出力。
5. 六轴全部使能后先保持；主端连续稳定 300 ms 后再进入关节空间相对跟随。每个轴的目标位置等于保持目标，加上该轴方向符号乘以主端相对起点的角度变化；比例暂按 1:1。目标变化限速取自运行时参数 max_rate。
6. 方向沿用 `docs/六轴对照.csv` 的 −1、+1、−1、−1、−1、+1。当前默认：ID1–ID4 **Kp 30**，ID5–ID6 **Kp 100**；Kd 采用 MuJoCo margin19 试验档 **1.5, 1.5, 1, 1, 2, 2**。这是 2027-01-02 的实机试调值，不是电机出厂固定参数，模型中的等效黏性阻尼尚无实机 Kd 对应验证。目标变化限速 0.5 rad/s，源角一阶滤波系数 0.08/ms。没有重力补偿，重载臂仍会下坠或滞后，必须机械支撑。Kd 不能设 0（DM 手册明确位置控制时 Kd=0 会震荡甚至失控）。
7. 驱动在上电预检中报告错误码时，固件每 250 ms 发一次 DM 清除错误命令（0xFB）并重查；有效反馈会清掉软件错误锁存。持续 5 s 仍未恢复才锁存驱动状态故障。
8. 灯光：使能并保持/跟随为绿色，主端缺失时保持也显示绿色；流程故障为橙色。观察和逐轴使能阶段仍显示主端链路状态。最终以 `g_follow` 和 SWD 读数为准。

## 开机音乐

机械臂 MC02 的板载蜂鸣器（PB15 / TIM12_CH2）每次上电会播放一段《只因你太美》的单音旋律：把“只因你太美 baby”的气口重复四遍。音高和时值在 [arm_status.cpp](RM2027-LFCore/4_Application/Arm/arm_status.cpp) 的 `kBootMelody` 表里，音量 `0.80`（PWM 占空比约 40%）。

它由 `arm_status::update` 每 1 ms 非阻塞推进，不占控制任务；音乐期间源状态提示音被暂存，结束后再补播。这个表是蜂鸣器单音简化版，不是和声编排；如果某个音高听起来不对，直接改表里的频率/时值即可。

## 上电顺序

优先让六台电机驱动的 24 V 先稳定，再给机械臂 MC02 上电；至少不要先让 MC02 单独跑很久再开电机。旧版固件从任务一启动就每 4 ms 向 CAN1 发查询，且这个发送不受 1.5 s 启动延时约束；如果 MCU 先上电、电机驱动后上电，CAN1 可以在没有应答的情况下进入 error-passive/bus-off，`bus_ok` 一直不通过，预检停在 Observe。重刷会重置 FDCAN，所以会出现“每次都要重刷才使能”的现象。新版已经把 1.5 s 延时期间的发取消掉，并加入 Observe 的 CAN1 重初始化恢复；但硬件上仍建议电机先供电或与 MCU 同时供电。

## 固定启动姿态与 Home

- 本版把 `arm_follow.hpp` 的 `kFixedInitialRad[6]` 作为固定启动姿态和 `home_target[6]`。当前值（ID1→ID6，rad）为 `-1.9609747, 0.6361103, 0.9401464, 0.8500051, 2.1964369, 2.3298912`，来自 2027-01-02 02:16 的六轴失能反馈（对应原始码 `27627, 34435, 35232, 34984, 38495, 38843`）。改姿态必须更新该常量并重新构建。
- 冷启动时六轴驱动必须全部失能，且反馈都在固定姿态 ±`kFixedInitialWindowRad`（当前 0.03 rad，约 1.72°）内，才会进入使能/保持；否则停在 Observe，`reason=InitialPose`，不发送使能。失能状态下把六轴摆回窗口后，预检会自动继续。
- 如果上电时已有轴处于使能状态（例如只复位 MCU、电机 24 V 仍在），沿用原安全策略：按反馈当前位置接管并保持，不强制拉到固定姿态；`home_target` 仍是固定初始角，显式 `HOME` 才回到它。
- 手动 `HOME`（`g_follow_request=0x484F4D45` 或 `follow_view.py --home`）：以 0.2 rad/s 慢速回到固定初始角，到位后进入 Hold 并锁住，不自动重新跟随。
- 调试器 `STOP`（`0x53544F50` 或 `--stop`）：先按同样路径回固定初始角，然后进入 Fault/失能锁存；不再立即失能。
- `DISA`（`0x44495341` 或 `--disable`）：立即 Fault/失能，不回 home，保留作真正的硬停。
- 首次 Hold 之后，`DriveState`、`Temperature`、`Bus`、`Tx`、`FeedbackTimeout`、`Timing` 故障会先尽力回固定初始角，再进入 Fault/失能。这是 best-effort：电机故障、总线断开、驱动不听令时只能部分移动或完全不动，不能保证到达；30 s 未到位同样进入 Fault。
- 主端断流/状态无效/跳变仍是保持最后目标并自动恢复 Follow，不触发归位；`SourceState`（非有限目标）仍直接锁存 Fault。
- 归位动作只下发 MIT，不读主端；`home_target`、`home_ready`、`home_reason` 可从 `g_follow_link` 读出。`kFixedInitialRad` 是固定软件参考，不是经过零位开关或机械基准验证的机械零位，也没有硬限位和断电绝对位置一致性验证。

## 自动撤销与锁存

以下情况先尝试归位（首次 Hold 之后），随后进入 Fault 并锁存，**不会自动恢复**：

- CAN1 Bus-Off / Error-Passive，发送或接收错误计数达到 96，或接收 FIFO 丢帧；
- 任一轴反馈超过 20 ms、状态不是 1、收到驱动错误码或温度达到 90 ℃；
- 本任务调度间隔超过 20 ms，或 MIT / 使能帧入队失败；
- 调试器 `STOP`。

`DISA` 是立即失能，不走归位。`SourceState`（目标非有限）直接 Fault，不走归位。

主端相关的超时、状态无效、角度跳变、`homed` 位变化不锁存故障：六轴会退回保持当前目标；主端恢复并静止 300 ms 后按首次建立的映射恢复 Follow。偏差不超过 0.5 rad 的轴由限速追齐，超过则继续保持并要求重新对齐；不重新取零点。`homed` 位变化只记录 `reference_changed`，不锁定。

故障后会向**本镜像实际发过使能命令的轴，以及上电时接管的已使能轴**（均记录在 `commanded`）循环发送失能。上电预检发现状态 1 不再锁存“驱动状态”故障，而是直接接管该轴；只有错误码、状态 8～15、反馈/温度/总线问题才继续判故障。

## 停止与查看

- 硬件上先支撑机械臂，并保留独立断电手段。软件停不下来时直接切断电机动力。
- 调试器：`g_follow_request` 写 `0x53544F50` 是 STOP（先归位再失能），`0x484F4D45` 是 HOME（归位并锁住保持），`0x44495341` 是 DISA（立即失能）。本构建地址可在同版 ELF 查得；`follow_view.py` 会自动读取符号地址。
- 控制器 Key 软复位：RM26/RM27 的 `keys` 字节（p[24]）由 `arm_link::Sample.keys` 带进 `Source.keys`。保留 **bit7 = 0x80** 作为复位标志；检测到 `0->1` 上升沿时调用 `Controller::reset(now)`，清掉当前阶段、Fault、home、相对映射和 1.5 s 启动状态，然后重新预检使能；不会断电机 24 V，电机保持原状态，上电后按现有逻辑接管/使能。按住不重复触发。
  控制器侧当前 `controller/applications/key.c` 的 `key_data` 只用了 bit0~bit2（KEY1~KEY3）；把你要用的 Key 并上 `0x80` 即可。`g_follow_link.source_keys` 可在 SWD 看当前 keys。
- 只读查看：

```powershell
python arm\follow_view.py --samples 10
python arm\follow_view.py --home
python arm\follow_view.py --stop
python arm\follow_view.py --disable
```

脚本通过 SWD 读 `g_follow`（80 个 uint32）、`g_follow_tuning`、`g_follow_link`（39 个 uint32）和 `g_arm_view` 摘要，核对板卡 UID，默认不暂停 CPU。`--home` 写 HOME、`--stop` 写 STOP、`--disable` 写 DISA。`--elf` 可指定与板上镜像一致的 ELF。报告包含 `motor_error_mask`、每轴 `motor_error_code` 和每轴反馈年龄，用于区分驱动故障、反馈超时和链路问题；`g_arm_view` 摘要给出 UART 字节/错误、RM26/RM27 计数、源 `online/flags`、CAN `psr/ecr` 和原始帧表；`g_follow_link` 给出 holds/resumes/references、hand_mismatch、reference_changed、断流间隔、每轴 tracking_error/torque_raw/velocity_raw、home_ready/home_to_fault/home_reason/home_target 和 source_keys。注意 `arm/watch.py` 固定使用 Monitor ELF 的地址，不能直接用来读 FOLLOW 镜像。

运行中可在 SWD 改 `g_follow_tuning`（14 个 float）调整 Follow，无需重烧：`kp[6]`、`kd[6]`、`max_rate`、`filter`。当前默认值为 `30,30,30,30,100,100` / `1.5,1.5,1,1,2,2` / `0.5` / `0.08`。越界或 NaN 会被固件退回默认值；Kp/Kd 写 0 会被接受，Kd=0 只应在失能或机械自由状态下用于隔离，不要当作位置控制参数。`follow_view.py` 会同时打印这组值。Teach/Z 回放当前使用编译默认增益，不读取这份运行时变量；如果要单独测试回放增益，需要另行改默认并重烧。要逐轴排查，可把非目标轴的 Kp/Kd 先写 0，让它们保持使能但不产生 MIT 出力，前提是机械臂有可靠支撑。

## 必须注意的边界

- 六台驱动的 `CAN Timeout` 在 DMTool 截图中都是 0；本固件无法证明驱动在失去 CAN 指令后会自行退出使能。MCU 死机、板子掉电、CAN 线断开时，不能依赖本固件发送失能；要有独立断电。
- 主端当前固件的 `drive_enabled=0`，它只提供角度输入，不是带力反馈的主手。主端未校零时本版仍能使用，因为它使用相对零位；但这不改变主端角度未标定的事实。
- 1:1 传动比、绝对零位、真实机械限位和断联制动都还没有实测。本版的固定启动/Home 姿态是软件参考值；进入 Follow 时仍取主端相对零位，不保证与 03:57 的参考姿态或机械零位重合。
- **腕部可能仍是机械差动。** 旧臂的 M5/M6 明确使用差动映射，项目文档只留下“先核实新腕部是否机械差动”，之后一直没有实测。当前固件仍按单轴独立映射。若手动转动新腕部的一个电机时另一个 ID 也联动，或只有末端 1/2 轴无法稳定跟随、持续高电流发热，不要继续用增益掩盖；先测出差动矩阵再改映射。代码顶部的 [arm_follow.hpp 注释](RM2027-LFCore/4_Application/Arm/arm_follow.hpp) 已标出这一点。
- 本版不做 MIT 参数写入、机械回零开关、夹爪、重力补偿或逆解；固定启动姿态和 `HOME` 回到的是 `kFixedInitialRad`，不是机械零位。每次上电的实际姿态必须落在启动窗口内才可能使能；固定值、窗口或增益一旦修改，都要重新构建，不能只烧旧 `.bin` 中的符号。
