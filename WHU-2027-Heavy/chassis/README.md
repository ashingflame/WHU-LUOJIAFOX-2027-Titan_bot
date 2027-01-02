# WHU 2027 重装 · MC02 六轮底盘

正常控制采用 [VT13 直连与云台跟随](./云台跟随.md)。[EmberProbe](./EmberProbe调试.md) 用于观察状态和独立点动，USB CDC 作为备用调试入口。控制任务和轮速环见 [底盘源码导读](./底盘源码导读.md)。

板端使用 STM32H723、FreeRTOS 和 RM2027-LFCore。六轮上电默认在模式 3 等待遥控使能。遥控置 0 档、左杆回中并松开 WASD 后切入 N 档用左杆或 S 档用键盘。两档都可以平移；云台相对角有效时同时跟随云台转向，回中只停止平移，回 0 档撤销输出。裁判系统、功率分配和超电任务尚未接入。整车跟随和带载参数待实测。
 
与[云台工程](../gimbal/) 配套的 CAN3 协议和状态变量见[云台说明](../gimbal/README.md)。IMU 帧与 MiniPC 数据不会给车头相对角续期。当前没有独立的 `0x301` 数据源时，六轮仍可平移，只是不转向。

## RM26 六轴转发与只读检查

默认底盘保留六轮、CAN2 机构、CAN3 跟随、舵机和指示灯。上电后 Yaw 和 Pitch 反馈齐全时仍会锁位，台架只看数据时保持执行机构动力隔离。机械臂观察版只收数据。CAN2 监听专版不启动转发。

- 单个 UART7 循环 DMA 同时接收 921600 8N1 的遥控和自定义帧。[分帧器](RM2027-LFCore/4_Application/Chassis/vt13.cpp) 按完整帧分流，校验 A5 的长度、CRC8 与 CRC16。
- [转发器](RM2027-LFCore/4_Application/Chassis/arm_forward.cpp) 仅选 0x0302、30 字节载荷、版本 0x26。校验角度与状态字段，过滤重复和倒退时戳。源故障和未校零状态均保留，禁止据此授权运动。USART10 用 DMA 发送 39 字节。仅改写复位位及相应的 CRC16，其余字段保持原值。同一轮 UART7 轮询若收到两帧、源时戳相差 40 ms、六轴在线且状态相同无故障，且上次发送完成距今不足 100 ms，发送空闲时可依次转发。前帧仅在本轮启动，等待达到 2 ms 或 HAL 忙就丢弃前帧。超时恢复时优先最新帧。最新帧自底盘接收起 40 ms 未发则丢弃。未收到新数据时不补发。
- 默认版由 VT13 左上角自定义键（整帧 bit63）独占机械臂软复位请求。H/Ⅱ（bit62）仍暂停底盘并取消待发请求，不能用它给机械臂断电。手柄 C 板仍可发送旧 KEY 位，底盘在转发时屏蔽该位。
- 仅在 C 档（0）、摇杆和拨轮回中、扳机松开、无 WASD，且 RM26 手柄六轴在线、已校零、未启动力反馈且无故障时识别。左自定义键先松开至少 100 ms，长按至少 1 秒后松开，确认释放 20 ms 后开始 160 ms 的发送窗口。遥控或手柄帧中断达 100 ms、暂停、切档或状态不符时取消。无新帧不补发。
- 仅在窗口内的新帧中置 `keys` bit7（`0x80`，载荷 `p[24]`、整帧 `frame[31]`）。配套 Follow 版在上升沿清除故障锁存并重新预检，可能重新使能或接管电机。C 档不能保证机械臂失能。
- 联调看 `chassis_app::g_arm_relay_keys`。原始手柄键值和置位帧数为 `rx_keys`、`rx_reset_frames`，VT13 左键和识别次数为 `vt13_left`、`vt13_requests`。USART10 发送完成时更新 `tx_keys`、`tx_reset_frames`，正常约 4 帧。臂板实收看 `g_follow_link.source_keys & 0x80`。
- 默认底盘还向 USART10 发送独立的 VT13 键帧：A5、载荷 3、命令 0x0312，包含 F/G/Z 状态；VT13 有效时约每 20 ms 一次。它不依赖 RM26 手柄源帧，也不改写源帧的 keys 字节。配套统一臂板固件为 [arm/UNIFIED.md](../arm/UNIFIED.md)；旧 FOLLOW/TEACH 镜像会解析键帧但不会使用 F/G/Z。
- 底盘 USART10 PE3 TX 对臂板 USART10 PE2 RX，115200 8N1，共地，两板各自供电。端口见[项目基准](../docs/项目基准.md)。

### C 板 KEY 相对零点候选版

在底盘目录用 `make test ARM_RESET_KEY=cboard` 测试，`make board-chassis ARM_RESET_KEY=cboard` 构建到 `build/cboard-key`。常规构建仍为上述 VT13 版。两版只能选择一个复位来源。

候选版只接受 RM26 手柄板载 KEY 短按产生的 bit7。短按 60～350 ms，松开后 C 板发送约 160 ms。底盘要求遥控在 C 档、摇杆及拨轮回中、扳机和 WASD 松开、六轴在线、手柄无故障且无动力输出。允许 `flags=0` 或 `1`，不伪造已校零状态。需要先收到连续至少 100 ms 的低电平，重连时已置位的请求不补发。VT13 左键无复位功能，H/Ⅱ 保留底盘暂停和取消待发请求功能。

观测 `g_arm_relay_keys.rx_reset_frames` 和 `tx_reset_frames`。臂板通过 USART10 接收，现有 Follow 版会清除故障、重新预检并可能使能。通过预检且两端静止后，臂板用两端各自的当前位置建立相对映射。取样时刻晚于按键。此功能不写手柄编码器零位，不恢复断电前姿态，不提供手柄动力回位。手柄角度在断电或编码器计数中断后不能作为绝对位置。

### 默认版状态检查

在 WHU-2027-Heavy 目录中运行 `python chassis/watch_arm.py --samples 16`。脚本使用本台底盘的 UID、Horco 和本地默认版 ELF/BIN，回读核对后在 `chassis/build/default/uart7-*.csv` 保存快照，不复位、不占用 COM18。旧的 `rm26_rx/watch.py` 只适用独立诊断固件。

| 观察项 | 判断依据 |
|---|---|
| radio 和 led | 遥控帧和灯效任务计数，各自独立 |
| frames0302、accepted | 完整短帧和通过字段、时间戳检查的样本 |
| started、completed、tx_errors | USART10 启动、完成与错误次数。完成仅表示底盘发出 |
| `g_arm_relay.replaced`、`expired` | 新数据取代的待发帧数、在底盘等待过期的帧数 |
| `g_arm_relay_timing.pair_starts` | 启动双帧转发的次数，后帧仍受过期和错误处理约束 |
| `g_arm_relay_timing.rx_gap_ms`、`rx_max_ms`、`rx_late` | UART7 通过检查的相邻样本间隔、开机后最大间隔、超过 100 ms 的次数 |
| `g_arm_relay_timing.tx_gap_ms`、`tx_max_ms`、`tx_late` | USART10 相邻发送完成间隔、开机后最大间隔、超过 100 ms 的次数。收发间隔在下一帧到来或发完时才更新，断流期间看 `now_ms - last_ms` 和 `now_ms - last_tx_ms` |
| 臂板 `python arm/watch.py --samples 11` | Horco 接臂板时查看 USART10 字节、RM26 计数与 link。请区分链路有效和源端校零状态 |

回归测试在 chassis 目录执行 `make test`。可另用 `build/default/test_wheels.exe --arm <原始39字节连续帧.bin>` 进行混流回放，比对转发字节及机械臂解码结果。

## 1　接线与构建

六台 C620 接 CAN1（PD0 RX、PD1 TX），拨弹盘 M3508 与 Yaw、Pitch GM6020 接 CAN2（PB5 RX、PB6 TX），VT13 接 UART7（PE7 RX），云台板接 CAN3（PD12 RX、PD13 TX），舵机控制线接 PE13（TIM1_CH3，50 Hz，脉宽 500~2500 µs，调试变量 `g_servo_pulse_us`）。编译产物统一放在 `build/` 下，按版本分文件夹并区分命名（同目录生成 `.elf`、`.hex`、`.bin`，EmberProbe 选择对应的 `.elf`）：

| 版本 | 编译指令（在本目录 PowerShell 执行） | 产物目录与固件名 | 说明 |
| --- | --- | --- | --- |
| 默认版 | `.\build.cmd default test`（或 `.\build.cmd` 只编译） | `build/default/WHU_2027_Heavy_Chassis_Default.elf` | CAN1 六轮、CAN2 机构上电锁位、CAN3 云台 |
| CAN2 只读监视版 | `.\build.cmd monitor test`（或 `.\build.cmd monitor` 只编译） | `build/can2_monitor/WHU_2027_Heavy_Chassis_CAN2_Monitor.elf` | CAN2 只收反馈不下发指令，用于核对机构电机 ID |

`test` 参数表示编译前先跑 PC 端测试；不带 `test` 则只编译固件。脚本会优先使用本机 MSYS2 的 UCRT64 编译器和 GNU Make，不烧录。

在 **Git Bash**（本目录下）可以这样编译（`cmd` 后写 `//c` 避免 `/c` 被转换成盘符路径）：

```bash
# 方式一：调用 build.cmd
cmd //c "build.cmd default test"   # 默认版测试 + 编译
cmd //c "build.cmd monitor test"   # CAN2 只读监视版测试 + 编译

# 方式二：直接 make
make test && make board-chassis -j8                                          # 默认版
make test CAN2_MONITOR_ONLY=1 && make board-chassis -j8 CAN2_MONITOR_ONLY=1   # CAN2 只读监视版
# 只编译不跑 PC 测试时，去掉 make test 部分即可
```

| CAN1 设备 | 电调 ID | 反馈帧 | 电流指令帧 |
| --- | --- | --- | --- |
| 四角麦轮 | 1～4 | `0x201`～`0x204` | `0x200` 的第 1～4 槽 |
| 右全向轮 | 5 | `0x205` | `0x1FF` 的第 1 槽 |
| 左全向轮 | 6 | `0x206` | `0x1FF` 的第 2 槽，后两槽置零 |

三路 CAN 均使用经典 CAN、1 Mbit/s、标准帧、8 字节。两组电流帧由同一个任务发送。CAN1 的 `0x205`、`0x206` 为中轮反馈，云台相对角由 CAN3 的 `0x301` 提供。

[CAN2 三台机构电机与 CAN3 IMU](./CAN2机构与云台IMU.md) 使用独立的反馈和控制状态。**默认版上电后，Yaw、Pitch 同时在线即锁住当前位置，无需写入调试命令。** 拨弹盘保持停机。ID 暂定为 1、2、3，未核对前请选 `build/can2_monitor/WHU_2027_Heavy_Chassis_CAN2_Monitor.elf`（CAN2 只读版）。

## 2　USB 备用调试

先将 `g_wheel_cmd.mode` 切回 0，确认闭环已退出。模式 1、2 只接受 EmberProbe 的运动指令，USB 仍能发 `STOP`。两个入口共用同一套速度环、斜坡和故障保护。

固定好底盘，六轮架空，保持可随时断电。接入板载 USB 数据口，打开虚拟串口，可选 115200 8N1。先不发命令，检查状态行中的 `CAN1`、`online=3F`、`active=00` 和 `bo=0`，分别表示端口正确、六轮反馈都在线、未使能和未报告总线关闭。没有串口输出时可通过 SWD 查看 `g_wheel_status`。关闭自动循环发送，**每条命令整行发送，末尾带 CR 或 LF**。

| 命令 | 行为 |
| --- | --- |
| `W 5 200` | 右全向轮以正向 200 RPM 点动，其他五轮零电流。只需被选轮在线 |
| `W 6 -200` | 左全向轮反向点动 |
| `V 300 0 0` | 前进，1～4 号目标 300 RPM，5、6 号目标 255 RPM，按轮缘线速度匹配 |
| `V 0 200 0` | 左移，四个麦轮等幅，5、6 号轮闭环保持零速 |
| `V 0 0 400` | 逆时针转向，四角等幅，5、6 号目标分别为 +165 和 −165 RPM |
| `V 200 50 -100` | 前进、左移、顺时针旋转叠加，六轮目标依次为 150、250、350、50、129、211 RPM |
| `ALL 100 100 100 100 100 100` | 依 ID 顺序直接指定六轮转子 RPM，不做几何换算 |
| `V 0 0 0` | 六轮闭环维持零速，仍可输出制动电流 |
| `STOP` | 清积分和前馈历史，向两组发零电流，解除零速保持 |

1. 先分别给 1～6 号发 `W <ID> 200`，观察轮子底部是否向车尾运动。方向不符只改 [chassis_config.hpp](RM2027-LFCore/4_Application/Chassis/chassis_config.hpp) 中对应的 `kForwardSign`，再重新编译。前四个符号取自英雄，后两个按架空前进时观察到的反向现象修正为右 5 正、左 6 负。修正后的实物方向仍需架空复核。
2. 再分别测试直行、横移和转向。横移时 5、6 号轮的驱动轴目标为零，侧向滚子自由滚动。零速保持没有位置环，不能保证轮轴角度绝对不变。
3. USB 及探针手动调试上限为 ±2000 转子 RPM，VT13 跟随上限为 `kMaxRcRpm`（当前 3000 RPM），平移杆量另乘可调系数 `g_follow_scale`。转向来源：板间 0x301 相对角 > 云台 IMU 闭环时的 yaw 编码器相对角 > 云台无 IMU 时 VT13 拨轮直给角速度。电流命令上限 ±3000 原始单位，斜坡每 2 ms 最大变化 10 RPM。每条有效 USB 运动命令从接收起有效 1000 ms，重复发送会续期。需要提前退出请发 `STOP`。USB 复位、挂起或断开回调也会撤销命令。串口程序关闭时若设备未检测到断线，由超时保护退出。
4. USB 每 100 ms 报告一次。每轮 `ID=目标/反馈/指令电流/温度/错误字节`，目标为限速和斜坡之后的值，电流为施加安装方向前的指令值。在线与激活掩码最低位是 ID 1。离线时可能显示最后一次反馈，以 online 为准。lost、fail、bo 分别表示接收丢失、发送失败计数及 Bus-Off 标志。
5. `V` 和 `ALL` 要求六轮全部在线。被选轮超过 10 ms 无有效反馈、温度达到 70 ℃、错误字节非零、无效命令或发送故障都会退出驱动。恢复后需要新命令。Bus-Off 时先排查接线、终端和总线负载，排除故障后重新上电。总线故障时软件发零不保证电调实际收到，零电流也不代表瞬间停转。

## 3　混控与尺寸

参数集中于 [chassis_config.hpp](RM2027-LFCore/4_Application/Chassis/chassis_config.hpp)。以四角麦轮轴心矩形的中心为旋转中心，车头为 +x，左侧为 +y，逆时针为正。下表尺寸来自机械模型，单位为 mm。

| 量 | 1～4 号麦轮 | 5、6 号全向轮 |
| --- | --- | --- |
| 轴线纵向位置 x | 前 +203.5，后 −203.5，轴距 L ≈ 407 | 两轮均为 −6.8，位于旋转中心后方 |
| 轮距 | W = 383 | B = 383，5 号在右，6 号在左 |
| 含滚子外径 | Dm ≈ 157.76 | Do = 152.4 |
| 传动 | M3508 原装减速箱 | M3508 配 XROLL，轮轴 RPM = 转子 RPM × 17/268 |
| LFCore 总减速比（转子 RPM / 轮轴 RPM） | im = 3591/187 ≈ 19.20321 | io = 268/17 ≈ 15.76471 |

`V F S R` 使用单个麦轮的转子 RPM 作为三个分量的单位。F 向前，S 向左，R 是逆时针旋转给单个麦轮带来的转速分量。45° 麦轮的等效旋转力臂为 (L + W)/2 = 395 mm。两侧全向轮主动方向沿前后，取纵向分量 `vx_i = vx − ω y_i`，对应力臂 B/2 = 191.5 mm。后移 6.8 mm 只影响 `vy_i = vy + ω x_i`，该方向由滚子自由滚动。

- 直行时按轮缘线速度匹配。由 `v = π D n / (60 i)` 得中轮转子转速系数 `a = (Dm / Do) × (io / im) ≈ 0.849814`。
- 转向时再乘力臂比，得到 `k = a × B / (L + W) ≈ 0.411999`。
- 例如 `V 300 0 0` 的中轮目标为 254.94 RPM，取整为 255 RPM。按模型尺寸反算，麦轮与中轮轮缘速度分别约为 129.05、129.07 mm/s。

| ID | 1 | 2 | 3 | 4 | 5 右 | 6 左 |
| --- | --- | --- | --- | --- | --- | --- |
| 逻辑目标 | F+S+R | F−S−R | F+S−R | F−S+R | aF+kR | aF−kR |
| 安装符号 | − | ＋ | ＋ | − | ＋ | − |

四角乘安装符号后与英雄的 `[-F-S-R, F-S-R, F+S-R, -F+S-R]` 一致。先叠加各分量，超过上限时六轮等比缩小，最后四舍五入到整数 RPM。发送方向由 DjiMotor 处理，速度环读原始转子 RPM 时乘同一个方向。减速比同时用于驱动的输出轴角速度换算和整车混控，PID 反馈仍为转子 RPM。`W` 和 `ALL` 指令直接控制选定电机，不乘 a 或 k。

## 4　代码入口和验证范围

- [app_chassis.cpp](RM2027-LFCore/4_Application/Chassis/app_chassis.cpp) 由 main 初始化，Control_Task 按 2 ms 执行反馈、控制和两组发送。
- [chassis_bus.cpp](RM2027-LFCore/4_Application/Chassis/chassis_bus.cpp) 只负责配置六台电机和调用 [LFCore 电机驱动](RM2027-LFCore/2_Device/Motor/MOTOR_USAGE.md)。使用 MotorBase 注册和分发、DjiMotor 读取、setCommand 与 sendGroup，不另写电机协议。
- [chassis_controller.cpp](RM2027-LFCore/4_Application/Chassis/chassis_controller.cpp) 的 mixWheelRpm 负责混控。六个 LFCore PID 分开存储积分和目标历史。英雄 RMUC 的 `chassis_task.c/.h` 用 m/s 和逐拍积分，因此 Kp、Kf 乘原速度系数，Ki 另除以 0.002 s。中轮增益暂用麦轮初值。
- [wheel_debug.cpp](RM2027-LFCore/4_Application/Chassis/wheel_debug.cpp) 接收 SWD 变量提交和 USB 指令，[wheel_usb.cpp](RM2027-LFCore/4_Application/Chassis/wheel_usb.cpp) 输出状态。VT13 已接入，哨兵自主控制未启动。
- [tests/test_wheels.cpp](tests/test_wheels.cpp) 在 PC 上调用实际应用、PID 和 DJI 驱动，替代硬件时钟、调度和 CAN 收发。检查轮序、速度合成、零速制动、超时及故障退出。无法覆盖实际 USB 枚举、总线负载、实时性或带载表现。
- 以 Makefile 和当前源文件为准。保留的 CubeMX 模板中仍含其他外设，重新生成会影响任务、初始化与 USB 回调，合并时需核对改动。
