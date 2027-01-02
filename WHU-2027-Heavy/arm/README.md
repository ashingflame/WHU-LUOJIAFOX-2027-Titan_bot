# Arm · MC02 机械臂观察版

> **当前整车操作镜像：统一版 [UNIFIED.md](UNIFIED.md)。** 一个臂板固件完成上电安全失能、Follow、VT13 F 使能/反馈回零失能、失能示教、MC02 轨迹保存和 VT13 Z 固定动作回放。构建命令为 `make -C arm UNIFIED=1 all test`。旧的 [TEACH](TEACH.md)/[FOLLOW](FOLLOW.md) 只保留作调试、对比和回归镜像，不再作为比赛主镜像。

**旧车载六轴手动示教与断电保存** 的独立 [TEACH 固件和操作流程](TEACH.md) 只作回放参数参考；上电等待指令，失能后采集车载反馈，支持双区保存、重新加载和显式回放。请勿用 FOLLOW 的操作脚本控制 TEACH。

[整车项目基准](../docs/项目基准.md) · [六轴对照表](../docs/六轴对照.csv) · [旧臂分析](../docs/旧臂分析.md)

默认观察版已在臂板回读验证，只监听 USART10 和 CAN1。[底盘默认版](../chassis/README.md)已集成 USART10 转发。用两端增量核对传输，臂板的源健康标志还要求校零、六轴在线且无故障。默认观察版、独立查询版、校准版和追踪版均无使能、写零、改参数或跟随指令；新增的可动跟随版会主动输出，见 [FOLLOW.md](FOLLOW.md)，不能当作只读固件。

## 默认观察版的灯光和蜂鸣

默认观察版复用底盘 PA7 单颗 WS2812 和 PB15 蜂鸣器驱动。只启动 TIM12_CH2。串口与 CAN 仍由 1 ms 任务轮询，灯每 40 ms 刷新一次。统一版同样链接旧 `arm_status` 的开机单音旋律（PB15/TIM12），但仍使用自己的模式灯色，不显示旧彩虹/状态灯。

| 指示 | 含义 |
|---|---|
| 蓝色呼吸，上电一声 | 等待连续有效的串口数据 |
| 彩虹流水 | 手柄六轴在线，尚未校零。约 4 秒一圈 |
| 绿色呼吸 | 手柄六轴在线，已校零且无故障标志 |
| 橙色呼吸 | 收到手柄状态，但存在离线轴或故障标志 |
| 红色闪烁，三声 | 连接曾经建立，随后持续断流 |

首次连通或恢复后，链路连续有效 400 ms，响两声并显示对应手柄状态。接收器超时为 160 ms，指示器在链路无效持续 320 ms 后才报断流。指示延迟只用于防止灯和提示音反复切换。灯色只反映手柄和板间串口，不能证明车载电机已反馈或可以使能。机械臂 CAN1 默认只监听。

调试器查看 `arm_status::diagnostics` 中的 mode（按表从 0 到 4）、frames、rgb、buzzer_ok、beeps_started 和 playing。[接线图](../docs/MC02-UART10-P15.png) 与 [PDF](../docs/MC02-UART10-P15.pdf) 采用板端俯视方向。独立 DM 查询构建不包含本提示模块。

## 独立构建

在 `WHU-2027-Heavy` 内运行。需要 GNU Make、MSYS 工具、Arm GNU Toolchain 和用于主机测试的 g++。各命令可单独执行，省略 test 仅构建固件。

```powershell
.\chassis\build.cmd default test
.\gimbal\build.cmd test
.\arm\build.cmd test
```

| 目标 | 输出前缀（各有 .elf、.hex、.bin） |
|---|---|
| board-chassis | chassis/build/default/WHU_2027_Heavy_Chassis_Default |
| board-gimbal | gimbal/build/WHU_2027_Heavy_Gimbal |
| board-arm | arm/build/WHU_2027_Heavy_Arm_Monitor |

可动跟随版单独构建，不能与 `TRACE`、`CALIBRATION`、`DM_QUERY` 同时选择：

```powershell
make -C arm FOLLOW=1 all test
```

输出为 `arm/build/follow/WHU_2027_Heavy_Arm_Follow.elf/.hex/.bin`。该镜像在预检后自动使能，但冷启动要求六轴都在固定启动姿态 `kFixedInitialRad` 的 ±0.03 rad 窗口内，否则停在 Observe 且不使能；主端在时跟随，主端缺失时保持，不是只读固件；首次上电前先看 [FOLLOW.md](FOLLOW.md)。`follow_view.py` 用 SWD 读取状态，`--stop` 写停止请求。

本机使用 Arm GCC 14.3.1、MinGW g++ 8.1.0。主机编译器若不在 PATH，在当前 PowerShell 会话将其 bin 目录加到 PATH 即可。本次使用 `D:\clion-toolchain\clion-toolchain\clion工具链组件\mingw64\bin`。链接沿用原工程脚本，有 LOAD 段 RWX 告警。底盘默认版存在上电锁轴行为，不能当作整车只读固件。

## 程序结构

- [Makefile](Makefile) 显式列出模块。角色 3、独立启动入口、静态任务、IRQ、构建目录。直接复用同仓库 chassis 的 MC02 HAL、外设初始化、CMSIS、FreeRTOS、CRC、启动汇编和链接脚本，不依赖底盘编译产物。不能单拷 arm 目录构建。后续若修改共享外设初始化，三目标一起回归。
- [main.c](Core/Src/main.c) 保留 MC02 时钟、MPU、缓存和 HAL 时基，跳过底盘 GPIO 和业务初始化。[freertos.c](Core/Src/freertos.c) 仅启动 ArmMonitor 业务任务。观察版不主动打开可控电源。
- [app_arm.cpp](RM2027-LFCore/4_Application/Arm/app_arm.cpp) 以 1 ms 周期读取 USART10 循环 DMA 和 CAN1 FIFO。USART10 使用 PE2 接收，115200 8N1，DMA2 Stream4，512 B 对齐缓冲。CAN1 以 1 Mbit/s 经典 CAN 监听模式启动，不发送、不应答。总线上需要其他正常节点完成应答。若设备仅在收到命令后反馈，监听到零帧不能证明故障。
- [arm_link.hpp](../shared/arm_link.hpp) 解析观察帧。源时间戳重复、倒退或故障使健康标志无效。100 ms 只用于观察。间隔满 160 ms 后接受新的不重复时戳作为基线，再收到递增时戳才恢复链路标志。
- [test_arm.cpp](tests/test_arm.cpp) 用 controller 的 69 B 故障帧及 39 B 未校零帧、拆包粘包、逐字节损坏、非有限数、超时与回绕做主机测试。未模拟实际 DMA、中断、线束或电机。

## 观察变量与下一步

调试器观察 `g_arm_monitor`，`uart_bytes` 为收到的字节数，`uart_errors`、`poll_gaps` 为错误及调度超期计数。查看 `link.frames_0302` 和 `link.frames_0311` 区分 RM26 与 RM27 候选帧。查看 `link.frames/rejected/invalid/stale` 区分完整帧、候选帧错误、载荷无效和时戳异常。`link.sample` 保存最近完整帧，包括故障帧。`source_fresh` 只表示源端数据健康，不能直接授权动作。`can_frames/can_last_id/can_last_ms/can_lost` 反映总线流量和 FIFO 丢失事件，不代表六轴在线。

后续在 `2_Device/Motor` 按实际型号实现协议，在 `4_Application/Arm` 分开关节配置、映射、反馈快照、保护状态机和固定周期控制。单独保留 Monitor 目标，避免试验参数进入默认可动固件。

## 看六轴数据

从整车目录运行 python arm/watch.py --samples 10，省略 --samples 持续刷新。按探针、MCU UID 和完整 BIN 核对后读取 RAM，日志写入 arm/build/arm-时间.csv。观察 g_arm_view.can.ids 的原始帧 ID、标准或扩展帧、DLC、接收次数和最近数据，最多 32 组。在线掩码 online 和 q_by_id 来自控制器，顺序为末端 ID1 到车体 ID6。CAN1 的反馈帧 ID 见[六轴对照表](../docs/六轴对照.csv)。transport_fresh 只表示上游时戳持续推进，未校零时 source_fresh 仍低。

## 独立 DM 状态查询版

在 arm 目录使用 make DM_QUERY=1 all test，输出在 build/dm_query。使用 python arm/watch.py --query-image 只读查看。该版 CAN1 正常模式可应答总线，关闭自动重发。上电后无主动查询，须经调试器单独触发，每次启动最多一轮。仅适用于已核实的独立 DM 总线。

按[厂商 C++ 示例](https://github.com/dmBots/motor-control-routine/blob/master/orin%E8%BD%BD%E6%9D%BFcan%E6%8E%A7%E5%88%B6%E8%BE%BE%E5%A6%99%E7%94%B5%E6%9C%BA%E4%BE%8B%E7%A8%8B/dm_hw/src/hardware_interface/damiao.cpp#L1667-L1692)发送标准帧 0x7FF、4 字节、节点号低字节 / 00 / CC / 00。仅查询 1 至 6，每 80 ms 一台，三轮结束。三次发送失败、发送超时或总线关闭提前终止。仅记录查询后 25 ms 内 8 字节标准帧且首字节低四位与请求节点一致的候选回复。g_dm.axis 留存原始值和实收反馈 ID。mask 是本轮曾应答的位图，不表示持续在线。未确认每轴量程前不换算物理量。


### 2027-01-01 机械臂 CAN1 状态查询记录

在 1 Mbit/s 经典 CAN 上逐台查询，18 次发送、18 次匹配回复，未匹配 0，发送失败 0。下表取每台最后一次原始值。未校准量程，位置、速度和力矩均为编码值。

| 节点 | 反馈帧 ID | 应答数 | 状态码 | 位置 | 速度 | 力矩 | MOS | 转子 |
|---|---|---|---|---|---|---|---|---|
| 1 | 0x000 | 3 | 0 | 28521 | 2047 | 2047 | 26 | 24 |
| 2 | 0x000 | 3 | 0 | 40333 | 2047 | 2048 | 26 | 24 |
| 3 | 0x000 | 3 | 0 | 31935 | 2047 | 2048 | 26 | 24 |
| 4 | 0x012 | 3 | 0 | 31830 | 2048 | 2046 | 25 | 24 |
| 5 | 0x000 | 3 | 0 | 28322 | 2047 | 2047 | 27 | 23 |
| 6 | 0x000 | 3 | 0 | 35482 | 2047 | 2047 | 28 | 24 |

标准帧 0x000 共 15 帧，0x012 共 3 帧。当前六个节点用反馈数据第 0 字节低四位区分，不能只按 CAN 帧 ID 分轴。仅验证依次查询的应答。节点与实物轴的对应关系仍按用户提供的顺序。未使能、未运动、未改参数或零位。

测试后恢复了原彩虹灯观察版，回读与备份一致。该版只监听 CAN1，重启后未见主动上报。记录包括 [查询结果](build/survey_20270101/check.txt)、[查询版总线快照](build/arm-20270101-001803.csv) 与 [恢复后复测](build/arm-20270101-001820.csv)。

### 2027-01-01 01:17 · MIT 模式设置后的复测

[六轴对照表](../docs/六轴对照.csv) 记录了用户提供的六张 DMTool 参数截图。按 CAN ID 分组，ID1～3、ID4、ID5～6 分别使用不同的 PMAX、VMAX、TMAX。ID4 的反馈 ID 为 0x012，其余五轴共用 0x000。减速比来自驱动参数，关节外部传动和正方向尚待核实。所有截图均显示 CAN Timeout 为 0，断联保护效果待验证。TMAX 只用于报文换算，不代表安全出力上限。

[复测记录](../docs/机械臂MIT复测-20270101-0117.csv) 保存各轴末次刷新结果。依次发出 18 次查询，每轴 3 次匹配，未匹配和发送失败均为 0。末次状态码均为 0。按[达妙示例的换算公式](https://github.com/dmBots/motor-control-routine/blob/master/orin%E8%BD%BD%E6%9D%BFcan%E6%8E%A7%E5%88%B6%E8%BE%BE%E5%A6%99%E7%94%B5%E6%9C%BA%E4%BE%8B%E7%A8%8B/dm_hw/src/hardware_interface/damiao.cpp#L2207-L2272)处理 16/12/12 位数据。各轴分时采样，位置以驱动器自身零位为参考。力矩列保留原始换算结果，未做零偏标定。

[watch.py](watch.py) 的查询版观察输出增加物理量。按查询槽位和反馈 ID 交叉检查，拒绝超出位宽的数据。仅显示各轴最后一次样本，不提供跟随目标。离线复测可在 arm 目录运行 `python -B -m unittest discover -s tests -p test_dm_feedback.py`。

现场已恢复彩虹灯观察版，首扇区 128 KiB 与备份一致。恢复后采样 3085 ms，USART10 新增 2886 字节、74 帧 RM26，串口错误、拒收、时戳异常增量均为 0。源端掩码 0x3F，标志 0x00。未校零使 invalid 增加 74，source_ok 为 0。CAN1 恢复被动监听后未见自发帧。现场日志保存在本机 build/mit_check_20270101_011705 和 build/arm-20270101-011749.csv。

### 2027-01-01 · 末端 ID1 单次空载使能与失能

现场确认输出端脱开、空载固定、可独立断电。使用临时台架程序，仅对 ID1 发送状态查询、一次使能、失能和复查，无位置、速度、力矩目标。[六条实测回包](../docs/ID1-20270101-enable-disable.csv) 按臂板毫秒时标记录。阶段 1 为初始查询，2 为使能，3 和 4 为两次失能，5 和 7 为后续状态查询。两次复查均为失能。相邻使能和失能反馈时戳相差 1 ms，不能据此推定精确出力时间。未验证 CAN 断线停机、带载或其他轴。测试后恢复原观察版并逐字节比对第一扇区。

离线核对可在 arm 目录运行 `python -B check_id1.py ../docs/ID1-20270101-enable-disable.csv`。仅适用于本次独立状态反馈记录，不能用于 watch.py 的最后一帧快照。

### 2027-01-01 · 六轴空载灯效与状态复测

现场确认六轴输出均已脱开负载、独立固定，有人守独立断电。临时台架程序共发送 137 次状态查询、6 条使能和 12 条失能。未发位置、速度、力矩目标，未改电机参数或零位。发送失败 0，异常反馈 0。[155 条状态回包](../docs/六轴空载使能失能-20270101.csv) 由臂板毫秒时标记录，阶段 1 到 6 分别为初查、依次使能、轮询、两轮失能、复查、再次复查。各节点均经历 0 → 1 → 0，两轮复查均为 0。最后一台进入使能与第一台退出使能反馈间隔 953 ms，不能由此断定现场 LED 实际亮灭。采样位置峰峰值最大为一个编码单位。

恢复原观察版后首扇区 128 KiB 与备份一致。重启后约 26 秒时 USART10 尚未收到手柄帧，需另行核实上游。断联保护、带载、零位和跟随未验证。单轴记录的 check_id1.py 不适用于本次多节点记录。

## 车载六轴往返记录

`make TRACE=1 -j8 all test` 生成独立的 `build/trace/WHU_2027_Heavy_Arm_Trace` 和主机测试。默认观察版、静态校准版与这个版本使用不同的内存布局。请用匹配当前镜像的 ELF 符号定位 `g_trace` 和 `g_arm_view`。旧版 watch.py 的镜像不能用于本版本。

上电等待，接到一次明确采集请求后轮询 CAN1。仅发送 dm_query 定义的达妙状态查询，约每 10 ms 查一个 ID，顺序为 1 至 6，每个轴间隔约 60 ms。单轮限时 60 秒，最多保存 6000 条。采集中重复触发不会延时。非失能状态、反馈错配、丢帧、超时或发送错误会提前停止。状态 0 为等待，1 为记录中，2 为正常结束，3 为异常停止。开机或下一轮采集会覆盖板上记录，先导出再开始新一轮。

记录由 8 个 uint32 头字段和 count 个样本组成。每个样本前 4 字节为臂板收到回复时相对本轮起点的毫秒数，后 4 字节高 16 位为 ID，低 16 位为位置原码。只使用有效样本。分别核对起点、极值、回位、旁轴变化和是否有跨圈跳变。方向以现场确认的视角为准。灯效仍反映手柄链路，车载 CAN 采集独立运行。
