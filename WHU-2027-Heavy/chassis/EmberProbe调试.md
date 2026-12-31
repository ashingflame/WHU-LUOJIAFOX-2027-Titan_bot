# MC02 六轮底盘 · DAP-LINK 实时调试

只需 DAP-LINK 连接电脑和 MC02 的 SWD 口。调试时板载 USB 数据线可以不接。六台 C620 仍接 CAN1，供电按底盘原接线。上电默认是 VT13 跟随待机（模式 3）。调试前遥控置 0 档，核对[板间 CAN 与接线](./云台跟随.md)。**固定底盘，六轮全部架空，准备好独立断电手段。** 烧录、复位、附加和断点调试前先断开电机动力电源。

CAN2 机构联调见 [拨弹盘、Yaw 和 Pitch](./CAN2机构与云台IMU.md)。**默认版上电自动锁定两轴**，复位也会重新触发。核对电机 ID 用 [CAN2 只读版](./build/can2_monitor/WHU_2027_Heavy_Chassis_CAN2_Monitor.elf)。`g_mechanism_scan` 按反馈 ID 记录，`g_mechanism_status` 按暂定轴名记录。只读限制只覆盖 CAN2，六轮控制仍有效。附加与烧录前断开电机动力并支撑好俯仰轴。

## 1　选对固件和探针

1. 在 VS Code 打开[仓库根目录](../../.vscode/settings.json)或直接打开 [chassis](./.vscode/settings.json) 均可。按 `Ctrl+Shift+B` 跑 PC 测试并编译轮组 CAN1、板间 CAN3 版，CAN2 只读监视版在任务列表单独选择。编译任务只生成文件。
2. 按接口标识连接 SWDIO、SWCLK、GND。MC02 工程将 PA13、PA14 分别配置为 SWDIO、SWCLK。若探针需要 VTref，按其说明接目标参考电压，勿把供电输出接到另一电源输出。
3. 展开 EmberProbe 的 **MCU 配置**，选择自己的 CMSIS-DAP 探针。调试器脚本用 `interface/cmsis-dap.cfg`，目标脚本用 `target/stm32h7x.cfg`（STM32H723VGT6）。已配置 OpenOCD、SWD 和初始时钟 1000 kHz。
4. 在侧栏选择 [云台 CAN3 版 ELF](./build/can1-yaw3/WHU_2027_Heavy_Chassis_CAN1_YAW3.elf)。仅改接云台 CAN2 时选 [CAN2 备选固件](./build/can1-yaw2/WHU_2027_Heavy_Chassis_CAN1_YAW2.elf)。侧栏按工作区保存路径，旧的 `build/can1/` 文件不会自动切换到新版。下载和独立采样前核对路径。F5 使用所选启动项中的 ELF。
5. 首次更新用侧栏 **下载**，完成后让程序运行。重新编译后刷新变量列表，确认所选 ELF 与板上固件相同。只看波形或点动时使用 **实时变量 → 开始**，无需按 F5。

| 操作 | 行为 |
| --- | --- |
| 实时采样 | 运行中读取变量、画波形、写入下表中的 32 位命令字段 |
| F5 选择「附加调试」 | 不烧录，连接时可能暂停 |
| F5 选择「测试、编译、烧录并停在 main」 | 重新下载固件并停在入口，继续运行后控制任务才开始 |

本机使用 EmberProbe 0.9.6、插件配套的 OpenOCD 和 MSYS2 UCRT64。换电脑时按本机安装位置调整 `emberprobe.armToolchainPath` 与 `emberprobe.gdbPath`。[实时变量说明](https://github.com/BakeSheep/EmberProbe-MCU-Flash-Debug/blob/HEAD/docs/guide/variables.md) 和 [烧录与调试说明](https://github.com/BakeSheep/EmberProbe-MCU-Flash-Debug/blob/HEAD/docs/guide/flash-debug.md) 可核对插件行为。

### 下载失败时的检查顺序

1. 先停止实时采样和调试。查看 EmberProbe 的 OpenOCD 日志。若在识别探针后出现 `CMSIS-DAP command CMD_INFO failed`，说明读取探针自身信息就失败了，先排查 USB、探针占用和探针供电。
2. 保持电机断电，断开板和探针电源后分开两者，只把探针直连电脑测试。探针能应答后，再断电接回 SWD 并检查目标芯片识别。不要用擦除芯片来处理探针超时。
3. 下载校验通过并恢复运行后，检查 `g_wheel_status.can=1` 和 `g_wheel_status.follow.yaw_can`。后者应与所选版本一致，默认是 3。

## 2　先读状态

在 **ELF 全部变量** 搜索 `g_wheel_status`，展开成员，用 **+** 添加观察项。先确认 `tick_ms` 持续增长、`can=1`、`output.active=0`。确认无待执行指令后，给架空的轮组上电，查看反馈。

| 只读观察项，均在 `g_wheel_status` 下 | 正常现象或含义 |
| --- | --- |
| `follow.rc_mode`、`follow.rc_age_ms` | VT13 档位和数据年龄，0 停车，1 摇杆，2 键盘 |
| `follow.rc_frames`、`follow.yaw_frames` | 通过校验的遥控帧数和控制任务接收的相对角样本数，正常接收时持续增加 |
| `follow.rc_errors`、`follow.yaw_errors` | 两路输入的异常次数，包括解析、DMA 或总线异常。断流另看两路年龄 |
| `follow.yaw_can`、`follow.yaw_deg`、`follow.yaw_age_ms` | 板间接口、相对角与数据年龄。无有效数据时年龄为 `UINT32_MAX` |
| `follow.armed`、`follow.active`、`follow.command.wz_rad_s` | 允许使能、正在跟随和角速度请求 |
| `follow.rc_dial` | VT13 拨轮归一化值（−1～1），云台未进入 IMU 闭环时它是角速度来源 |
| `g_mechanism_status.mode`、`yaw_relative_deg` | 云台控制模式：0 停止、1 编码器锁位（无 IMU）、2 IMU 闭环（有云台姿态）。`yaw_relative_deg` 是云台相对车头的 yaw 偏角，模式 2 下底盘用它跟随 |
| `feedback.online` | 六轮在线为 63（0x3F）。最低位对应 ID 1，第 4 位对应 ID 5，掩码为 16 |
| `bus_off`、`rx_lost`、`tx_failed` | 总线关闭标志为 0，接收丢失和发送失败计数应无持续增长 |
| `output.state`、`output.active` | 状态和闭环使能掩码。右全向轮 ID 5 单轮为 16，左全向轮 ID 6 单轮为 32，整车为 63，退出后为 0 |
| `output.target[4]`、`feedback.rpm[4]` | 5 号轮经斜坡限制的目标和方向修正后的实测转子 RPM，放到同一波形图 |
| `output.current[4]` | 5 号轮施加安装方向前的电流指令，单位为 C620 原始值，建议单独设纵轴 |
| `feedback.temperature[4]`、`feedback.error[4]` | 5 号轮温度与错误字节，离线时的历史值不能当作新反馈 |

下标为 ID 减 1。波形先设 100 Hz，实际频率取决于探针和观察项数量。控制任务运行在 500 Hz，波形会跳过部分控制周期，各成员也可能来自相邻周期。

### 从转子转速换算轮子转速

`mode = 1` 的 `rpm`、`output.target[i]`、`feedback.rpm[i]` 都以电机转子 RPM 为单位。**车轮每秒圈数 = 转子 RPM ÷ 减速比 ÷ 60**。按[当前配置](./RM2027-LFCore/4_Application/Chassis/chassis_config.hpp)换算如下。

| 轮组 | 减速比 | 转子 200 RPM | 转子 1000 RPM | 转子 2000 RPM |
| --- | ---: | ---: | ---: | ---: |
| 麦轮 ID 1～4 | 3591/187 | 0.17 圈/秒 | 0.87 圈/秒 | 1.74 圈/秒 |
| 全向轮 ID 5、6 | 268/17 | 0.21 圈/秒 | 1.06 圈/秒 | 2.11 圈/秒 |

表中假设转速稳定。单轮点动从零升到 2000 RPM 的目标斜坡约需 0.4 秒，包含在 1 秒点动内。判断是否跟上时，把同一轮的目标和反馈放在同一张图里。若目标已稳定而反馈持续接近零，再排查该轮。

| 模式 | 转子转速限制 |
| --- | --- |
| 0 USB、1 单轮、2 混控、4 探针跟随 | 有效速度输入为 −2000～2000 RPM，超出范围拒绝并停车。混控后若有轮子超过 2000 RPM，六轮等比缩小 |
| 3 VT13 云台跟随 | 摇杆满量程和混控后的六轮目标限于 ±`kMaxRcRpm`（当前 3000 RPM） |
| 5 定时轨迹、6 轮轴同速 | 默认禁用。切换到这两个模式会停车，提交启动序号将返回 `Invalid` |

### 舵机调试

PE13 / TIM1_CH3 输出 50 Hz 舵机 PWM，总周期 20 ms（20000 µs），脉宽 500~2500 µs。目前没有输入映射，直接用铅笔图标把 `g_servo_pulse_us` 加入写入列表修改脉宽（单位 µs，超出范围按 500/2500 截断），默认 1500。舵机控制任务每 10 ms 把该值写入比较寄存器。

### 平移杆量系数

`g_follow_scale`（float，默认 0.5）乘在 VT13 归一化后的平移杆量（`[-1, 1]`）上，下一拍生效，不用重烧。例如 0.5 时满杆只给一半车体速度，2.0 时半杆就到最高速度。范围：负数按 0（等于松杆），超过 3 按 3，NaN 回退 1。满杆的轮速仍被 `kMaxRcRpm`（当前 3000 RPM，见 [chassis_config.hpp](./RM2027-LFCore/4_Application/Chassis/chassis_config.hpp)）限制，系数大于 1 只会让低杆量更快到顶，不会超过最高速度。后续接入底盘功率控制时，这里的量程与电流限幅会一起调整。

`g_yaw_forward_deg`（float，默认 0）是实测标定量：云台正对车头时 yaw GM6020 的累计编码器角（`g_mechanism_status.feedback.yaw.travel_deg`）。底盘跟随云台的 `yaw_relative_deg = travel_deg − g_yaw_forward_deg`。云台进入 `GimbalMode::Imu` 前该值不影响控制。

`g_dial_yaw_rate`（float，默认 1.0 rad/s）是 VT13 拨轮满偏对应的车体角速度，实时生效，上限 5 rad/s（跟随环角速度上限）。拨轮输出 `wz = −rc_dial × g_dial_yaw_rate`。

`g_mechanism_status.head_power`（bool）是云台板 5V 供电使能的当前状态（PE9 / TIM1_CH1，0 或 100% 占空比）；`g_head_power_force`（int8，−1 自动 / 0 强制关 / 1 强制开）用于**台架**覆盖自动判定。自动逻辑：收到云台新的完整姿态组即上电，超过 500 ms 无新姿态组断电。

## 3　第一次点动右全向轮

搜索 **`g_wheel_cmd`**，用铅笔图标把成员加入写入列表。逐个写入并检查回读，使用数值输入，关闭重复写入。**最后一次写 `seq` 才提交**。不要改写状态、PID 内部变量、电流或 CAN 缓冲区。

| 顺序 | 写入 | 检查 |
| --- | --- | --- |
| 1 | `mode = 1`，`seq = 0` | 选单轮模式。等 `tick_ms` 更新，确认 `output.active=0` |
| 2 | `id = 5`，`rpm = 200` | 只准备参数，轮子应保持未使能 |
| 3 | `seq = 1` | 仅右全向轮（ID 5）闭环点动，目标在约 40 ms 内从 0 升至 200 RPM。观察轮子底部是否朝车尾运动 |
| 4 | 等待 1 秒，或提前写 `seq = 0` | 超时状态为 3，手动停车为 2。确认 `output.active=0`，电流指令归零，等待轮子停稳 |
| 5 | `id = 6`，`rpm = 200`，最后 `seq = 2` | 检查左全向轮，观察数组下标改为 5。按相同方法逐轮核对 1～4 号 |

每次提交使用与当前值不同的非零 `seq`，例如 1、2、3。保持原值不会续期。改变模式会先停车并记下当时的序号，切换完成后再写新序号。仅改参数不会改变正在执行的指令。发现方向相反先停车，再修改 [kForwardSign](./RM2027-LFCore/4_Application/Chassis/chassis_config.hpp#L14) 对应符号，重新编译和下载。

## 4　六轮组合

逐轮确认方向后写 `mode = 2`，等状态刷新。每次都填全三个分量，最后改变 `seq`。三个分量以麦轮转子 RPM 表示，正方向为前进、左移、逆时针。表中为斜坡结束后的目标，实际反馈还受负载和调参影响。

| 动作 | forward | left | yaw | ID 1～6 目标 RPM |
| --- | ---: | ---: | ---: | --- |
| 前进 | 300 | 0 | 0 | 300，300，300，300，255，255 |
| 左移 | 0 | 200 | 0 | 200，−200，200，−200，0，0 |
| 逆时针 | 0 | 0 | 400 | 400，−400，−400，400，165，−165 |
| 叠加 | 200 | 50 | −100 | 150，250，350，50，129，211 |

**手动调试模式 1、2、4 停车写 `seq = 0`。** 三个分量全填 0 后提交会使六轮闭环保持零速，仍可能输出电流。超时只撤销驱动，轮子可能惯性滑行。拔掉探针或停止采样不会立即通知 MCU。控制任务正常运行时，从最后一次有效提交起 1000 ms 后撤销驱动。暂停 CPU 会同时暂停软件保护，带动力时不要打断点、单步或暂停。

状态码依次为 0 空闲、1 运行、2 停车、3 超时、4 参数无效、5 轮子离线、6 电机故障、7 总线故障。异常后先排查，恢复不会自动重放。若插件显示写入结果不确定，先核对实际回读和使能状态，避免重复触发。

## 5　切回 USB

写 `seq = 0`，再写 `mode = 0`，确认停稳后按 [USB 备用指令表](./README.md) 操作。模式 1～6 忽略 USB 运动指令，USB 的 `STOP`、无效包和断开回调仍可撤销驱动。切换模式后需重新发指令。

## 6　检查 YAW 跟随

正常遥控使用 `mode=3`，由 VT13 档位使能和停车。按[跟随联调步骤](./云台跟随.md)观察角度、角速度和六轮目标。此模式不靠探针序号运行，保持 `seq=0` 无法禁止遥控使能。缺少板间相对角时仍可用 VT13 平移，只是不转向。停车使用遥控 0 档、USB `STOP` 或将 `mode` 切回 0。

单独测试云台板相对角时可在不接 VT13 的情况下使用 `mode=4`。先写 `seq=0`，确认停稳后切换模式。给 `forward=0`、`left=0`，最后改变 `seq` 为新的非零值，最长跟随 1 秒。此时 `yaw` 字段被忽略，角度必须来自云台板。若 VT13 在线且置 0 档，模式 4 也会停车。

## 7　定时架空测试（默认禁用）

默认构建只启用模式 0～4。模式 5、6 的代码保留在 [app_chassis.cpp](./RM2027-LFCore/4_Application/Chassis/app_chassis.cpp)，由 [chassis_config.hpp](./RM2027-LFCore/4_Application/Chassis/chassis_config.hpp) 末尾已注释的 `CHASSIS_ENABLE_TIMED_WHEEL_TESTS` 开关控制。该开关只在编译时生效。修改源码不会改变板上已有固件。

<details>
<summary>仅供编入定时测试的固件使用</summary>

### 90 秒轨迹（模式 5）

**只在底盘固定、六轮架空时测试。** 保留独立断电手段。烧录新版固件后刷新 ELF 变量，按名称添加读写项，勿沿用旧固件的地址。该测试可不接云台和 VT13。若接入了 VT13，0 档禁止测试，测试中拨回 0 档或已接入的遥控器失联都会停车。

1. 电机断电，程序正常运行，关闭重复写入。先写 `g_wheel_cmd.seq = 0`，再写 `g_wheel_cmd.mode = 5`。等 `g_wheel_status.tick_ms` 更新，确认 `output.active = 0`。
2. 给架空的轮组上电。确认 `feedback.online = 63`、`bus_off = 0`，六轮都处于停止状态。未接车时不能运行，离线启动请求不会在接车后补执行。
3. 单次写 `g_wheel_cmd.seq = 1` 启动。**提前停止写 `g_wheel_cmd.seq = 0`。** 拔掉 DAP 或停止采样不会中止轨迹。遇到失控立即断开电机动力。

观察 `g_wheel_status.trajectory`，其中 `cycle` 为第 1～3 轮，`phase` 为下表动作编号，`elapsed_ms` 为从启动起累计的毫秒数。方向以车体为准，转向从上方观察。每段 10 秒包含轮速斜坡过渡，速度为指令值。

| phase | 每轮时段 | 动作 | 斜坡稳定后 ID 1～6 的目标转子 RPM |
| --- | --- | --- | --- |
| 1 | 0～10 秒 | 前进 0.10 m/s | 232，232，232，232，198，198 |
| 2 | 10～20 秒 | 左移 0.10 m/s | 232，−232，232，−232，0，0 |
| 3 | 20～30 秒 | 逆时针 9°/s | 144，−144，−144，144，59，−59 |

90 秒后 `elapsed_ms = 90000`、`phase = 0`、`output.active = 0`，目标和电流指令归零，车轮可能惯性滑行。结束、提前停车或故障后不会自动重启。再次测试须先写 `seq = 0`，确认停稳并排除故障后再写 `seq = 1`。

### 10 秒六轮输出轴同速测试（模式 6）

**仅用于六轮全部架空的同速检查。** 麦轮和全向轮直径不同，轮轴同速时轮缘线速度有差异。模式 6 让六个轮子按车体前进方向转动 10 秒，每个轮子的减速后目标均为 40 RPM，约 1.5 秒一圈。模式 5 的轨迹和 VT13 跟随保持原值。

沿用模式 5 的固定、断动力、在线检查和停车要求，选择 `mode = 6`。切换前将 `seq` 置 0，核对六轮静止且 `output.active = 0`。准备就绪后单次提交 `seq = 1`，提前停车写 `seq = 0`。切换模式时保留的旧序号不会启动测试。模式 6 忽略 `id`、`rpm` 和混控字段。

斜坡结束后，目标转子转速依次为 768、768、768、768、631、631 RPM。将 `feedback.rpm[i]` 乘以 187/3591（麦轮）或 17/268（全向轮）得到实测轮轴 RPM。运行时 `trajectory.cycle = 1`、`phase = 1`，10 秒含起步斜坡。正常结束时 `elapsed_ms = 10000`，`phase` 和 `output.active` 均归零。

</details>
