# 工程机器人 - 电控代码文档

> RoboMaster SAS-2026 工程机器人| C型开发板（主控芯片：STM32F407） | FreeRTOS

---

## 目录

- [项目简介](#项目简介)
- [硬件平台](#硬件平台)
- [目录结构](#目录结构)
- [快速开始](#快速开始)
- [功能模块速览](#功能模块速览)
- [关键配置项](#关键配置项)
- [文档索引](#文档索引)

---

## 项目简介

本项目为中国科学院大学 SAS 战队 RoboMaster 2026 赛季工程机器人的嵌入式电控代码，运行于 STM32F407 C 型开发板，采用 FreeRTOS 多任务调度

主要功能：

- **六自由度机械臂**控制（达妙电机 + 柔性二指夹爪）
- **麦克纳姆轮底盘**运动学解算与速度闭环
- **云台、铰链**控制
- 与 **NUC 上位机**的 CAN 总线通信（接收 IK 关节角与 q_cmd 重力补偿力矩指令 / 发送末端位姿）
- **裁判系统**数据收发
- 双 C 板 CAN 通信（键鼠/遥控器信号转发）

---

## 硬件平台

| 组件 | 型号 / 说明 |
|------|------------|
| 主控 MCU | STM32F407IGHx（Robomaster C 型开发板） |
| 操作系统 | FreeRTOS |
| 机械臂关节 1 | 达妙 DM10010（大力矩关节） |
| 机械臂关节 2 | 达妙 DM8009 |
| 机械臂关节 3–6 / 夹爪 | 达妙 DM4310 |
| 机械臂、云台铰链电机 | 大疆 M3508（速度环控制） |
| 底盘电机 | 大疆 M3508 × 4（麦克纳姆轮） |
| 上位机 | NUC （CAN 与 C 板通信） |
| 通信总线 | CAN1（底盘/双板）、CAN2（机械臂/云台） |
| 遥控器接收机 | 天地飞et16（UART DMA） |
| 裁判系统 | RM 裁判系统（USART） |

---

## 目录结构

```
electric-control-miner-code/
├── SAS_Code/               # 主要业务逻辑
│   ├── arm_task.cpp/h      # 机械臂控制任务（主要维护）
│   ├── chassis_task.cpp/h  # 底盘控制任务（主要维护）
│   ├── gimbal_task.cpp/h   # 云台控制任务（主要维护）
│   ├── servo_task.c/h      # 舵机 / 气泵任务
│   ├── monitor_task.c/h    # 系统监控任务
│   ├── robot_total_mode_task.c/h  # 全局模式管理
│   ├── robot_config.h      # 机器人宏配置（功能开关）
│   ├── debug_config.h      # 调试宏配置
│   ├── sasml_bridge.h      # SASML 库桥接头文件（用于解决 pid.h include 的冲突）
│   ├── IO/                 # 输入输出驱动层
│   │   ├── arm_ik.c/h      # 机械臂 IK 编解码（主要维护）
│   │   ├── NUC_communicate.c/h  # NUC 上位机通信（主要维护）
│   │   ├── remote_control.c/h   # 遥控器输入
│   │   ├── referee.c/h     # 裁判系统
│   │   ├── oled_task.c/h   # OLED 显示
│   │   ├── tau_g.c/h       # 重力补偿力矩编解码（主要维护）
│   │   └── SerialEncoderCP.h    # 串行编码器（主要维护）
│   ├── Service/            # 底层服务层
│   │   ├── service_can.cpp/h    # CAN 接收回调解码（主要维护）
│   │   ├── board_communication.cpp/h  # 双板 CAN 通信（主要维护）
│   │   ├── can_link.cpp/h  # CAN 设备通用通信服务
│   │   └── service_init.cpp/h  # 系统初始化
│   └── UI/                 # 自定义 UI
│       ├── graphic_task.c/h
│       ├── graphic_lib.c/h
│       └── ui_interface.c/h
├── SASML/                  # SASML 中间件库
│   ├── Algorithm/          # PID 等控制算法
│   ├── Module/             # 电机控制模块（motor_ctrl）
│   ├── Drivers/            # 驱动（CAN/UART）
│   └── Utils/              # 工具函数
├── application/            # 原始基础应用层（INS、LED 等）
├── bsp/                    # 板级支持包（ADC、CAN、USART BSP）
├── components/             # 通用组件（PID、滤波器等）
├── configure/config.h      # 全局配置
├── Drivers/                # STM32 HAL 驱动库
├── Middlewares/            # FreeRTOS 及第三方中间件
├── Inc/ & Src/             # CubeMX 生成的外设初始化代码
├── MDK-ARM/                # Keil 工程文件
└── docs/                   # 项目文档（本目录）
```

---

## 快速开始

### 环境要求

| 工具 | 版本要求 |
|------|---------|
| Keil MDK-ARM | v5.36 及以上 |
| STM32CubeMX | 用于外设初始化（已生成，通常无需要重新生成） |
| CMSIS / ST-Link | 烧录与调试 |
| ARM Compiler | v5（AC5）或 v6（AC6） |

### 编译与烧录

1. 用 Keil 打开 `MDK-ARM/standard_robot.uvprojx`
2. 选择 `standard_tpye_c` 编译目标
3. 在 `SAS_Code/robot_config.h` 中确认宏配置（见[关键配置项](#关键配置项)）
4. 编译（`F7`），无报错后烧录（`F8`）

> **清理旧编译产物**：运行根目录下 `keilkilll.bat` 可清除所有 `.o` / `.axf` 中间文件。

---

## 功能模块速览

详见 [软件架构文档](1.%20Architecture.md) 与 [模块参考文档](2.%20Module_Reference.md)。

### 机器人全局模式 (`robot_total_mode_task`)

| 模式枚举 | 说明 |
|---------|------|
| `ROBOT_STATE_POWERLESS` | 无力模式，所有电机输出为 0 |
| `ROBOT_STATE_COMMON` | 普通车模式，正常控制 |
| `ROBOT_STATE_AUTO` | 自动模式（接收 NUC 指令） （工程机器人中不使用）|
| `ROBOT_STATE_SPINNER` | 小陀螺模式 （工程机器人中不使用） |

模式由遥控器拨杆 SC（`SWITCH_SC`）三档切换，键盘 C 键可切回普通车模式。

### 机械臂 (`arm_task`)

- 6 个关节 + 1 个夹爪，使用达妙电机 MIT 模式位置控制 + 重力补偿
- 铰链用以支持机械臂的垂直升降（M3508 速度环）
- 支持**方向模式**（笛卡尔空间末端位移）和**姿态模式**（末端 RPY 姿态调整）
- 支持**自动取能量单元 / 放能量单元**预设动作（开发中）
- 与 NUC 上位机通过 CAN1 交换关节角指令（`CAN_ARM_IK_Q_CMD_ID`）和末端位姿（`CAN_ARM_IK_POSE_ID`）

### 底盘 (`chassis_task`)

- 4 轮麦克纳姆轮，M3508 速度环 PID
- 编译期通过 `MINER_GIMBAL_CHASSIS` 宏启用

### 云台 (`gimbal_task`)

- Pitch / Yaw 双轴，DM4310 电机
- 含图传铰链（M3508 速度环）
- 编译期通过 `MINER_GIMBAL_CHASSIS` 宏启用

---

## 关键配置项

所有编译期功能开关集中在 `SAS_Code/robot_config.h`：

```c
#define MINER               // 启用工程机器人配置
// #define MINER_GIMBAL_CHASSIS   // 启用底盘+云台
#define MINER_ARM           // 启用机械臂
#define RC_OFFLINE_PROTECT  // 遥控器掉线保护
#define ARM_WITH_NUC        // 启用与 NUC 上位机的通信
```

调试开关集中在 `SAS_Code/debug_config.h`（当前项目调试采用 keil debug 功能，此配置暂不使用）：

```c
// #define GAME              // 比赛模式（关闭调试输出）
#define USE_MONITOR         // 启用系统监控
#define OLED_NUC_DECODED    // OLED 显示 NUC 解码信息
#define USE_LED             // 启用 LED 状态指示
#define LED_SERVO           // LED 指示舵机状态
```

---

## 文档索引

| 文档 | 说明 |
|------|------|
| [README.md](README.md) | 项目总览（本文档） |
| [1. Architecture.md](1.%20Architecture.md) | 软件架构、任务调度与数据流 |
| [2. Module_Reference.md](2.%20Module_Reference.md) | 各模块接口与关键参数说明 |
| [3. Config_and_Debug.md](3.%20Config_and_Debug.md) | 配置与调试指南 |
| [4. Operator Manual.md](4.%20Operator%20Manual.md) | 操作手键位与操作流程 |
| [5. Power Supply Layout.md](5.%20Power%20Supply%20Layout.md) | 供电拓扑说明 |
| [6. Signal Path Schematic.md](6.%20Signal%20Path%20Schematic.md) | 信号路径示意 |
| [7. Custom Controller Signal.md](7.%20Custom%20Controller%20Signal.md) | 自定义控制器通信 |
