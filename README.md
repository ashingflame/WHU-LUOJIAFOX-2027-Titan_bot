# WHU-2027-Heavy ｜ 2027 赛季重装机器人电控

[工程阅读框架](./工程阅读框架.md) · [底盘工程](./WHU-2027-Heavy/chassis/) · [云台工程](./WHU-2027-Heavy/gimbal/) · [CAN2 机构与云台 IMU](./WHU-2027-Heavy/chassis/CAN2机构与云台IMU.md) · [VT13 与云台跟随](./WHU-2027-Heavy/chassis/云台跟随.md) · [底盘源码导读](./WHU-2027-Heavy/chassis/底盘源码导读.md) · [EmberProbe 调试](./WHU-2027-Heavy/chassis/EmberProbe调试.md) · [研发日志](./WHU-2027-Heavy/研发日志.md)

本项目有三个独立编译的达妙 MC02（STM32H723VGT6）固件目标。[机械臂观察版](./WHU-2027-Heavy/arm/) 从 USART10 接收六轴候选帧，CAN1 只监听；另有可动跟随版 [arm/FOLLOW.md](./WHU-2027-Heavy/arm/FOLLOW.md)，默认构建仍是只读观察版。底盘默认版已集成 RM26 转发，臂板已实测收到六轴数据，提供状态灯和提示音。详见[工程阅读框架](./工程阅读框架.md)、[三板项目基准](./WHU-2027-Heavy/docs/项目基准.md)和[旧臂迁移分析](./WHU-2027-Heavy/docs/旧臂分析.md)。

[底盘板](./WHU-2027-Heavy/chassis/) 通过 UART7 接收 VT13，在 CAN1 控制六轮，在 CAN2 管理拨盘、Yaw 和 Pitch。默认版上电后两轴首次同时在线即锁定当前位置，拨盘保持停机。机构电机 ID 待核对，另有 CAN2 只读版。

[云台板](./WHU-2027-Heavy/gimbal/) 基于原始 RM2027-LFTemplate，使用板载 BMI088 和 USB CDC，经 CAN3 向底盘传送姿态与 MiniPC 数据，并接收独立的三路转速命令。云台 CAN1 的三台 M3508 暂定 ID 1～3，方向和限速待定，当前固件禁止电流输出。两板联调尚未实测。六轮跟随所需的车头相对角 `0x301` 仍需独立来源，云台板不会把 IMU 航向当成车头相对角。

## 1　整体代码框架

仓库按控制板划分固件工程。每个工程负责本板的启动、任务和硬件配置，应用通过 LFCore 调用算法和设备驱动。底盘沿用 2026 英雄的四角麦轮轮序和运动关系，按新的转速单位换算速度环初值。板级初始化、任务调度和电机通信采用 MC02 框架。

### 1.1　仓库目录

```text
WHU-2027-Heavy/
├── README.md                 整体架构和开发入口
├── 研发日志.md                多人协作与交接说明
├── devlog/                   每次改动的记录与模板
├── arm/                      MC02 机械臂观察版与可动跟随版，独立构建
├── docs/                     三板基准、旧臂分析和六轴对照表
├── gimbal/                   从原始 LFTemplate 复制的 MC02 云台工程
├── shared/                   板间通信的协议头文件
└── chassis/                  MC02 底盘固件，在此打开 VS Code
    ├── Core/                 MCU 启动后的初始化、外设、中断和任务创建
    ├── Drivers/              STM32 HAL 与 CMSIS
    ├── Middlewares/          FreeRTOS、USB Device 库和 ARM DSP 库
    ├── USB_DEVICE/           板载 USB CDC 接收回调和设备配置
    ├── RM2027-LFCore/        战队通用库和本车应用
    ├── tests/                PC 测试及硬件模拟接口
    ├── .vscode/              编译任务和 EmberProbe 调试配置
    ├── Makefile              板型、总线、源文件和构建目标
    ├── Core.mk               编译、链接和固件输出规则
    └── build.cmd             Windows 编译入口
```

### 1.2　LFCore 各层如何分工

| 层级 | 负责什么 | 这一版底盘怎样使用 |
| --- | --- | --- |
| [1_Middleware](./WHU-2027-Heavy/chassis/RM2027-LFCore/1_Middleware/) | 通用算法、外设驱动与性能统计 | [bsp_can.cpp](./WHU-2027-Heavy/chassis/RM2027-LFCore/1_Middleware/Driver/CAN/bsp_can.cpp) 收发 CAN 帧，[alg_pid.cpp](./WHU-2027-Heavy/chassis/RM2027-LFCore/1_Middleware/Algorithm/PID/alg_pid.cpp) 计算速度环 |
| [2_Device](./WHU-2027-Heavy/chassis/RM2027-LFCore/2_Device/) | 把设备协议封装成统一接口 | [MotorBase](./WHU-2027-Heavy/chassis/RM2027-LFCore/2_Device/Motor/dvc_motor.cpp) 注册电机、分发反馈，[DjiMotor](./WHU-2027-Heavy/chassis/RM2027-LFCore/2_Device/Motor/dvc_dji_motor.cpp) 解码 M3508 反馈、按组发送电流 |
| [3_LuojiaFox](./WHU-2027-Heavy/chassis/RM2027-LFCore/3_LuojiaFox/) | 框架公共定义、板型配置和检测模块 | 保留模板文件，当前底盘没有启动该层的检测任务 |
| [4_Application](./WHU-2027-Heavy/chassis/RM2027-LFCore/4_Application/) | 组合设备与算法，处理机器人的具体动作 | [Chassis](./WHU-2027-Heavy/chassis/RM2027-LFCore/4_Application/Chassis/) 负责轮组配置、指令选择、运动分解、闭环与故障退出 |

**判断一个模块有没有实际运行，先看源文件清单，再看初始化和任务入口。** [Makefile](./WHU-2027-Heavy/chassis/Makefile) 引入 [Core.mk](./WHU-2027-Heavy/chassis/Core.mk)，后者加载 [RM2027-LFCore.mk](./WHU-2027-Heavy/chassis/RM2027-LFCore/RM2027-LFCore.mk)。当前 LFCore 编译清单包含 CAN、PID、电机基类、大疆电机驱动和 `Chassis/*.cpp`。VT13 解码使用工程的 CRC16。底盘固件没有启动本板 IMU、裁判系统、超电和功率分配任务。

云台板使用自己的 [Makefile](./WHU-2027-Heavy/gimbal/Makefile) 和 [LFCore 清单](./WHU-2027-Heavy/gimbal/RM2027-LFCore/RM2027-LFCore.mk)。模板自带的 INS 任务与新增的 [Gimbal 应用](./WHU-2027-Heavy/gimbal/RM2027-LFCore/4_Application/Gimbal/) 通过任务间快照交接姿态。

### 1.3　底盘上电后代码如何运行

1. [main.c](./WHU-2027-Heavy/chassis/Core/Src/main.c) 配置 MPU、缓存、HAL、时钟和 GPIO，调用 `Chassis_Init()`。
2. [app_chassis.cpp](./WHU-2027-Heavy/chassis/RM2027-LFCore/4_Application/Chassis/app_chassis.cpp) 在 FDCAN1 注册六台 M3508，在 FDCAN2 注册三台机构电机，启动 UART7 DMA 接收 VT13。CAN3 上的 `0x301` 供六轮跟随，`0x02`、`0x04`、`0x302` 供双轴稳定。
3. [freertos.c](./WHU-2027-Heavy/chassis/Core/Src/freertos.c) 创建两个应用任务，`osKernelStart()` 启动调度。高优先级的 `Control_Task` 每 2 ms 运行一次，`WheelDebug_Task` 初始化 USB 并约每 100 ms 上报一次状态。
4. CAN 接收中断到达时更新电机反馈。控制任务按自己的周期读取反馈，所以一条点动命令生效期间，速度环会计算多次。

## 2　当前底盘代码框架

### 2.1　轮组与 CAN1

下图按俯视、车头朝上绘制。中轮轴线较四角麦轮矩形中心后移约 6.8 mm，示意图不按比例。

```text
                   车头 ↑
        ID 2 左前麦轮      ID 1 右前麦轮

                    ⊕ 旋转中心
        ID 6 左全向轮      ID 5 右全向轮

        ID 3 左后麦轮      ID 4 右后麦轮
```

六台 M3508 配 C620，共用经典 CAN1，速率 1 Mbit/s。ID 1～4 的反馈为 `0x201～0x204`，电流指令帧为 `0x200`。ID 5、6 的反馈为 `0x205、0x206`，电流占用 `0x1FF` 前两个槽。接入新设备前先核对标识符和发送任务，避免覆盖同一组电流。

### 2.2　一次控制周期

从 [Chassis_Control()](./WHU-2027-Heavy/chassis/RM2027-LFCore/4_Application/Chassis/app_chassis.cpp) 开始读。先分清三个数据结构，`Request` 表示本次要求，`Feedback` 是电机实测值，`Output` 保存本周期目标、使能状态和电流指令。

```mermaid
flowchart TD
    A["EmberProbe 写 g_wheel_cmd"] --> C["DebugInput 解析调试指令"]
    B["USB CDC 备用指令"] --> C
    C --> M["ChassisInput 选择入口并检查有效期"]
    R["VT13 使能与平移"] --> M
    Y["板间 CAN 相对 YAW"] --> M
    M --> T["跟随模式计算角速度和六轮目标"]
    T -->|Request| D["WheelController 更新请求并检查保护条件"]
    M -->|调试或停车| D
    E["CAN1 中断更新 DjiMotor 数据"] --> F["WheelBus 读取六轮反馈"]
    F -->|Feedback| D
    D -->|允许运行| G["目标斜坡与六路速度 PID"]
    D -->|停车或故障| K["撤销使能并清零输出"]
    G --> O["Output"]
    K --> O
    O --> H["WheelBus 发送两组电流指令"]
    H --> I["CAN1 上的六台 C620"]
    I -->|转速、温度和错误信息| E
    F --> J["g_wheel_status 调试快照"]
    O --> J
```

| 想查看或修改的内容 | 从这里进入 |
| --- | --- |
| VT13、板间相对角格式、启动和跟随环 | [云台跟随](./WHU-2027-Heavy/chassis/云台跟随.md) · [chassis_input.cpp](./WHU-2027-Heavy/chassis/RM2027-LFCore/4_Application/Chassis/chassis_input.cpp) · [chassis_follow.cpp](./WHU-2027-Heavy/chassis/RM2027-LFCore/4_Application/Chassis/chassis_follow.cpp) |
| 轮径、轴距、减速比、方向、PID 初值和保护阈值 | [chassis_config.hpp](./WHU-2027-Heavy/chassis/RM2027-LFCore/4_Application/Chassis/chassis_config.hpp) |
| 单轮与整车指令、序号提交、USB 备用和停车优先级 | [wheel_debug.hpp](./WHU-2027-Heavy/chassis/RM2027-LFCore/4_Application/Chassis/wheel_debug.hpp) 定义变量，[wheel_debug.cpp](./WHU-2027-Heavy/chassis/RM2027-LFCore/4_Application/Chassis/wheel_debug.cpp) 处理输入 |
| 运动分解、目标斜坡、速度闭环和失效退出 | [chassis_controller.cpp](./WHU-2027-Heavy/chassis/RM2027-LFCore/4_Application/Chassis/chassis_controller.cpp) 的 `mixWheelRpm()`、`update()` 和 `stop()` |
| 电机注册、反馈符号、两组电流和发送失败处理 | [chassis_bus.cpp](./WHU-2027-Heavy/chassis/RM2027-LFCore/4_Application/Chassis/chassis_bus.cpp) 与 [LFCore 电机接口](./WHU-2027-Heavy/chassis/RM2027-LFCore/2_Device/Motor/MOTOR_USAGE.md) |
| USB 状态上报和离线回归测试 | [wheel_usb.cpp](./WHU-2027-Heavy/chassis/RM2027-LFCore/4_Application/Chassis/wheel_usb.cpp) 与 [test_wheels.cpp](./WHU-2027-Heavy/chassis/tests/test_wheels.cpp) |

### 2.3　怎样理解六轮目标

整车的前进、左移、逆时针旋转三个分量以麦轮电机转子 RPM 表示。混控先按轮位叠加分量，再统一限幅、分步逼近目标。下表按 ID 1～6 排列，给出安装方向修正前的逻辑目标。

| 动作 | 四角麦轮目标 RPM | 全向轮目标 RPM（右 5、左 6） | 原因 |
| --- | --- | --- | --- |
| 前进 300 | 300，300，300，300 | 255，255 | 两类轮径和减速比不同，按轮缘线速度匹配 |
| 左移 200 | 200，−200，200，−200 | 0，0 | 中轮主动轴闭环保持零速，侧向由滚子自由滚动 |
| 逆时针旋转 400 | 400，−400，−400，400 | 165，−165 | 中轮只承担旋转速度在前后方向的分量 |

数组下标等于电调 ID 减 1。追踪右全向轮（ID 5）时，展开 `g_wheel_status`，把 `output.target[4]`、`feedback.rpm[4]` 和 `output.current[4]` 放在一起看。左全向轮（ID 6）用下标 `[5]`。前两项是转子 RPM，最后一项是 C620 电流指令原始值。详细推导见 [底盘参数与混控](./WHU-2027-Heavy/chassis/README.md) 和 [逐周期源码导读](./WHU-2027-Heavy/chassis/底盘源码导读.md)。

## 3　编译、调试与协作

在 Windows 上准备 GNU Make、PC 端 G++ 和 Arm GNU 工具链。在本 README 所在目录运行以下命令，脚本会先执行 PC 测试，再构建对应固件，整个过程不烧录。

```powershell
.\WHU-2027-Heavy\gimbal\build.cmd test          # 云台：产物在 gimbal/build/WHU_2027_Heavy_Gimbal.*
.\WHU-2027-Heavy\chassis\build.cmd default test   # 底盘默认版：产物在 chassis/build/default/WHU_2027_Heavy_Chassis_Default.*
.\WHU-2027-Heavy\chassis\build.cmd monitor test   # 底盘 CAN2 只读监视版：产物在 chassis/build/can2_monitor/WHU_2027_Heavy_Chassis_CAN2_Monitor.*
```

在 **Git Bash** 中也可以通过 `cmd //c` 调用脚本（`//c` 的双斜杠是为了防止 Bash 把 `/c` 转换成盘符路径），或跳过脚本直接执行 `make`：

```bash
# 方式一：调用 build.cmd
cmd //c "WHU-2027-Heavy\\gimbal\\build.cmd test"
cmd //c "WHU-2027-Heavy\\chassis\\build.cmd default test"
cmd //c "WHU-2027-Heavy\\chassis\\build.cmd monitor test"

# 方式二：在对应目录直接用 make（不经过 build.cmd）
cd WHU-2027-Heavy/chassis
make test && make board-chassis -j8                                   # 底盘默认版
make test CAN2_MONITOR_ONLY=1 && make board-chassis -j8 CAN2_MONITOR_ONLY=1  # 底盘 CAN2 只读监视版
cd ../gimbal
make test && make board-gimbal -j8                                    # 云台版
```

在 VS Code 中打开仓库根目录或 `WHU-2027-Heavy/chassis/`，按 `Ctrl+Shift+B` 默认测试并编译轮组 CAN1、云台 CAN3 版。EmberProbe 侧栏按工作区保存 ELF，默认版选 `chassis/build/default/WHU_2027_Heavy_Chassis_Default.elf`（CAN2 只读监视版选 `chassis/build/can2_monitor/WHU_2027_Heavy_Chassis_CAN2_Monitor.elf`）。使用 DAP-LINK 通过 SWD 采样，板载 USB CDC 可作备用。开始前先读 [接线、变量和点动步骤](./WHU-2027-Heavy/chassis/EmberProbe调试.md)。

**当前固件用于架空调试。** 上电进入 VT13 跟随待机，遥控置 0 档并回中，松开 WASD，确认相对角有效后再切入 N 或 S。即使平移为零，底盘也会跟随偏转的云台。遥控数据和角度超时分别为 100 ms 和 50 ms。点动指令有效期为 1 秒。默认构建已禁用 90 秒轨迹和 10 秒轮轴同速测试，选择模式 5 或 6 会停车。闭环保持零速时仍可能输出电流。暂停 CPU 会中断软件保护计时，带动力时请勿单步或打断点。

提交改动时，可按 [研发日志](./WHU-2027-Heavy/研发日志.md) 记录本人负责的内容、修改原因、验证结果和待办。涉及 CAN 分配、机械参数、调试变量或保护阈值的改动，请同步更新对应的底盘说明，方便下一位队员复现。
