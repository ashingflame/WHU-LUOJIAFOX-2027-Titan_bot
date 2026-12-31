# WHU-2027-Heavy 云台 MC02

本工程从原始 `WHURM2027_sentry_mc02-main/WHURM2027_sentry_mc02-main/RM2027-LFTemplate` 整目录复制。保留了模板的 CubeMX 工程、启动文件、HAL、FreeRTOS、USB、LFCore、[Makefile](./Makefile) 和 [Core.mk](./Core.mk)。使用模板原有的 `board-gimbal` 目标，板角色为 2。实际参与构建的模块见 [RM2027-LFCore.mk](./RM2027-LFCore/RM2027-LFCore.mk)。原有哨兵底盘、串口 Board_link、裁判、超电和 USB 参数服务的源文件仍在，云台固件没有链接这些任务。

**当前默认三路电流均禁用。** 云台 CAN1 暂按 M3508 和 C620 的 ID 1、2、3 收反馈。方向和允许的转子 RPM 上限尚未确定，[gimbal_config.hpp](./RM2027-LFCore/4_Application/Gimbal/gimbal_config.hpp) 中这两项均为零。各电机安装方向、限速和环路初值尚未上车验证。VT13 仍接底盘 UART7，Yaw 和 Pitch 两台 GM6020 仍由底盘 CAN2 管理。

## 构建和查看

在当前目录运行 `.\build.cmd test`，或在 VS Code 单独打开本目录，按 Ctrl+Shift+B。脚本先做 PC 测试，再执行模板的 `make board-gimbal -j8`，不烧录。两板共用 [shared](../shared/) 下的通信头文件。PC 联调用例另外使用 [底盘接收器](../chassis/RM2027-LFCore/4_Application/Chassis/imu_receiver.cpp) 和底盘测试桩。固件使用本目录内的原始 MC02 平台文件。

- 产物直接位于 `build/WHU_2027_Heavy_Gimbal.{elf,hex,bin}`（在本目录执行 `.\build.cmd test` 先测试再编译，或 `.\build.cmd` 只编译）。底盘使用另一份 ELF。
- 在 **Git Bash**（本目录下）编译：可执行 `cmd //c "build.cmd test"`（只编译用 `cmd //c "build.cmd"`，注意 `//c` 双斜杠防止路径转换）；也可直接运行 `make test && make board-gimbal -j8`（只编译则直接 `make board-gimbal -j8`）。
- 附加调试配置指向云台 ELF。附加可能暂停 CPU，软件超时也随之暂停。当前验证仅覆盖 PC 和编译。
- 查看云台 `g_gimbal_status` 的 `calibration`、`imu.valid`、`imu_errors`、`usb_rx`、`usb_bad`、`pc_sent`、`can_drops`、`command` 和 `wheels`。三路反馈均在线时 `wheels.online` 为 7。未完成配置时 `wheels.state` 为 `Unconfigured`。
- 查看底盘 `g_gimbal_link.pc`、`g_gimbal_link.last_request`、`g_gimbal_link.failures` 和 `g_mechanism_status.imu`。入队计数只反映本板提交，收到有效数据以对端状态为准。

## 模板中的任务

[main.c](./Core/Src/main.c) 调用 `bspInit` 和 `Gimbal_Init` 注册电机与 CAN3 接收回调。两个总线各自只初始化一次。[freertos.c](./Core/Src/freertos.c) 沿用模板的静态任务和栈。

| 原任务入口 | 周期 | 云台工作 |
| --- | --- | --- |
| [INS_Task](./RM2027-LFCore/4_Application/INS/app_ins.cpp) | 1 ms | SPI2 读板载 BMI088，使用原有低通滤波、Mahony 选项、多圈 Yaw 与 LFCore 系统状态 |
| [MiniPC_Task](./RM2027-LFCore/4_Application/Gimbal/app_gimbal.cpp) | 5 ms | 初始化 USB CDC，有新鲜姿态时回传 SP 帧。CDC 忙时跳过，不阻塞电机任务 |
| BoardLink_Task | 2 ms | 交替发送一组姿态或一组 MiniPC 数据，同一类数据间隔至少约 4 ms |
| Shoot_Task | 2 ms | 管理三台电机的反馈、独立转速请求、速度环和停机保护。无拨盘联动 |

上电需要连续 1000 份静止样本估计零偏。读取失败、无效加速度或采样间隔达到 5 ms 时重新校准。校准期间不发送姿态。保留模板 [ins_config.hpp](./RM2027-LFCore/4_Application/INS/ins_config.hpp) 的 Pitch 轴映射，当前为陀螺 X、欧拉角下标 2，Yaw 为 Z。实物安装方向尚未核对。Yaw 速率取机体角速度在世界竖轴的投影。模板示例的加热 PWM 未启动。

**车头相对角单独处理。** BMI088 输出启动参考系下的航向，不能单独确定底盘与云台之间的夹角。当前无标定后的相对角来源，云台不生成 `0x301`。底盘接收该帧的接口保留，只有姿态和 MiniPC 数据时不会启动六轮跟随。

## 26 英雄协议和重装扩展

对照本地 26 英雄 RMUC 的 `gimbal_task +VT13-imu/application/Self_aim.h`、`Self_aim.c`、`CAN_receive.c` 和 `gimbal_task.c`。USB 帧沿用英雄的紧凑布局。[协议转换](./RM2027-LFCore/4_Application/Gimbal/bridge.cpp) 按字节处理小端 float32，支持跨包、粘包、丢字节后重新寻找帧头。帧首为 ASCII `SP`，帧尾为小端 CRC16，初值 0xFFFF，反射多项式 0x8408，覆盖帧尾之前的全部字节。

| USB 方向 | 长度 | 从字节 2 开始的载荷 |
| --- | --- | --- |
| MiniPC → 云台 | 29 B | mode 为 1 B，接着是 yaw、yaw_vel、yaw_acc、pitch、pitch_vel、pitch_acc |
| 云台 → MiniPC | 43 B | mode 为 1 B，接着是四元数 wxyz、yaw、yaw_vel、pitch、pitch_vel、预留速度和 2 B 计数。模式、预留速度和计数填零 |

USB 角度用 rad，角速度用 rad/s，角加速度用 rad/s²。只转发校验通过的最近一份有效数据，最长有效期 100 ms。MiniPC 数据仅供底盘读取，不自动生成电机、指向或拨盘指令。

板间 CAN3 为 1 Mbit/s 经典 CAN 标准数据帧，DLC 8。偏移从 0 起。[姿态帧](../shared/imu_link.h) 和 [扩展帧](../shared/board_link.hpp) 由两板共用。

| ID | 方向 | 载荷和来源 |
| --- | --- | --- |
| 0x002 | 云台 → 底盘 | 4～7 为连续 Yaw 角，单位 °，沿用英雄字段 |
| 0x004 | 云台 → 底盘 | 0～3 为 Yaw 角速度，单位 rad/s，沿用英雄字段 |
| 0x302 | 云台 → 底盘 | 重装新增的 Pitch 角和角速度，单位 ° 和 rad/s |
| 0x310～0x312 | 云台 → 底盘 | 重装新增，依次转发 MiniPC 载荷的 6 个原始浮点数，每帧两个 |
| 0x313 | 云台 → 底盘 | 重装提交帧。依次为 0xA1、mode、16 位递增序号、源样本年龄 ms、零、16 位 CRC。断连用 0xA0 宣告无效 |
| 0x320 | 底盘 → 云台 | 重装独立请求。停机或使能标志、8 位序号、三路无符号 16 位转子 RPM。整数字段采用小端 |

姿态三帧按表中顺序同时入队，未用字段填零，底盘只接受 2 ms 内收齐的组，50 ms 失效。MiniPC 分帧的 CRC 覆盖 24 B 浮点载荷和提交帧前 6 B，4 ms 内按顺序收齐才更新。重复、过期、缺帧不续期。CAN3 的发送 FIFO 有四个槽，发送前要有足够空位容纳整组。

[底盘板间接口](../chassis/RM2027-LFCore/4_Application/Chassis/gimbal_link.cpp) 每 10 ms 发布请求。未分配 VT13 按键，默认只发布停机。请求必须由底盘业务独立提交，超过 30 ms 未更新即撤销。云台检查停机握手、请求序号和 50 ms 超时，任一路反馈丢失、过温、故障或 CAN 异常都会停止三路输出。当前配置即使收到使能也不发电流帧。
