# 软件架构文档

> 工程机器人电控代码 — 软件架构、任务调度与数据流

---

## 目录

- [软件架构文档](#软件架构文档)
  - [目录](#目录)
  - [整体架构分层](#整体架构分层)
  - [FreeRTOS 任务清单](#freertos-任务清单)
  - [模块依赖关系](#模块依赖关系)
  - [数据流说明](#数据流说明)
    - [遥控器控制流](#遥控器控制流)
    - [NUC 上位机 IK 控制流](#nuc-上位机-ik-控制流)
    - [末端位姿上报流](#末端位姿上报流)
    - [重力补偿力矩流](#重力补偿力矩流)
    - [双板通信数据流](#双板通信数据流)
  - [CAN 总线规划](#can-总线规划)
    - [CAN1](#can1)
    - [CAN2](#can2)
  - [双板通信机制](#双板通信机制)
  - [NUC 上位机通信](#nuc-上位机通信)
    - [电控 → NUC：关节角上报](#电控--nuc关节角上报)
    - [NUC → 电控：IK 关节角指令](#nuc--电控ik-关节角指令)
    - [NUC → 电控：重力补偿力矩](#nuc--电控重力补偿力矩)

---

## 整体架构分层

```
┌─────────────────────────────────────────────────────┐
│                   应用控制层 (SAS_Code)               │
│  robot_total_mode_task  arm_task  chassis_task       │
│  gimbal_task  servo_task  monitor_task               │
├─────────────────────────────────────────────────────┤
│                   IO / 交互层 (SAS_Code/IO)           │
│  remote_control  NUC_communicate  referee            │
│  arm_ik  tau_g  oled_task  SerialEncoderCP           │
├─────────────────────────────────────────────────────┤
│               通信服务层 (SAS_Code/Service)           │
│  service_can  board_communication  can_link          │
│  service_init                                        │
├─────────────────────────────────────────────────────┤
│                 中间件层 (SASML)                      │
│  motor_ctrl  PID  motor_damiao  motor_dji            │
├─────────────────────────────────────────────────────┤
│              板级支持 / HAL 层 (bsp / Drivers)        │
│  bsp_can  bsp_usart  bsp_led  bsp_laser              │
│  STM32F4xx_HAL  FreeRTOS  CMSIS-DSP                 │
└─────────────────────────────────────────────────────┘
```

---

## FreeRTOS 任务清单

| 任务函数 | 文件 | 执行周期 | 优先级（估算） | 说明 |
|---------|------|---------|------------|------|
| `robot_total_mode_task` | `robot_total_mode_task.c` | 事件驱动 | 高 | 全局模式仲裁，读遥控器决定机器人状态 |
| `arm_task` | `arm_task.cpp` | 2 ms | 高 | 6 轴机械臂 + 夹爪控制，MIT 模式 |
| `chassis_task` | `chassis_task.cpp` | 5 ms | 中高 | 麦轮底盘速度环 |
| `gimbal_task` | `gimbal_task.cpp` | 2 ms | 中高 | 云台 Pitch/Yaw + 铰链 |
| `servo_task` | `servo_task.c` | — | 中 | 气泵/舵机控制 |
| `monitor_task` | `monitor_task.c` | — | 低 | 系统心跳 / 掉线检测 |
| `oled_task` | `IO/oled_task.c` | — | 低 | OLED 状态显示 |
| `graphic_task` | `UI/graphic_task.c` | — | 低 | 裁判系统 UI 绘制 |

> 初始化等待时间：`arm_task` 初始化阶段等待 5000 ms（`ARM_TASK_INIT_TIME`），`chassis_task` 等待 500 ms

---

## 模块依赖关系

```
robot_total_mode_task
    └── provides: robotMode, keyBoardAndMouseHasChanged

arm_task
    ├── depends: robot_total_mode_task (robotMode)
    ├── depends: remote_control        (RC 通道值)
    ├── depends: NUC_communicate       (IK q_cmd)
    ├── depends: service_can           (CAN 接收回调)
    ├── depends: arm_ik                (关节角编解码)
    ├── depends: tau_g                 (重力补偿力矩)
    ├── depends: SASML/motor_damiao    (MIT 模式电机控制)
    └── depends: detect_task           (掉线检测)

chassis_task
    ├── depends: robot_total_mode_task
    ├── depends: remote_control / board_communication
    ├── depends: service_can
    └── depends: SASML/motor_dji       (M3508 速度环)

gimbal_task
    ├── depends: robot_total_mode_task
    ├── depends: board_communication   (接收机械臂板键鼠信号)
    ├── depends: service_can
    ├── depends: SASML/motor_damiao    (DM4310 云台电机)
    └── depends: INS_task              (IMU 姿态，可选)

service_can
    ├── depends: SASML/can_link        (CAN 设备通用通讯)
    └── depends: bsp/drv_can           (HAL CAN)

board_communication
    ├── depends: service_can
    └── depends: can_link
```

---

## 数据流说明

### 遥控器控制流

```
天地飞 16ets 接收机 (UART DMA)
    → remote_control (解析 SBUS 协议)
        → robot_total_mode_task (模式判断)
            → arm_task / chassis_task / gimbal_task (执行控制)
                → service_can.sendFrame()
                    → CAN 总线 → 电机
```

### NUC 上位机 IK 控制流

```
NUC (CAN1)
    → CAN_ARM_IK_Q_CMD_ID (0x211 / 两帧，含 state=0/1)
        → arm_ik.arm_q_cmd_on_rx_frame()
            → arm_q_cmd_get() (获取 q[1..6])
                → arm_task (启用 NUC 控制时应用关节角指令)
                    → MIT 位置控制 → 达妙电机 (CAN2)
```

### 末端位姿上报流

```
arm_task
    → 计算当前末端位姿 (ArmPose)
        → arm_pose_encode()
            → CAN_ARM_IK_POSE_ID (0x220)
                → CAN2 → NUC
```

### 重力补偿力矩流

```
NUC (CAN2)
    → CAN_ARM_TAUG_TOR_ID (0x301 / 两帧)
        → tau_g 解码 (map_i16_to_tau)
            → arm_task 叠加到 MIT 力矩输出
```

### 双板通信数据流

```
机械臂 C 板（主板）
    ← 遥控器 天地飞 16ets 接收机 (UART)
    → 打包 betweenTwoSTM_t
        → CAN1 (0x2FF/0x2FE/0x2FD)
            → 底盘/云台 C 板（从板）
                → chassis_task / gimbal_task 读取键鼠信号
```

---

## CAN 总线规划

### CAN1

| ID | 方向 | 功能 |
|----|------|------|
| `0x200` | 主 → 从（电控发）  | 底盘 M3508 × 4 群发控制帧 |
| `0x201`~`0x204` |  从 → 主（电机回）  |底盘四轮电机反馈帧 |
| `0x2FD`~`0x2FF` |  上 C 板 → 下 C 板  |双板通信（键鼠 + 模式） |
| `0x211` | NUC → 电控 | IK 关节角指令（两帧） |
| `0x220` | 电控 → NUC | 末端位姿（一帧） |
| `0x210` | 电控 → NUC | 关节角上报（两帧） |
| `0x301` | NUC → 电控 | 重力补偿力矩（两帧） |
| `0x521`~`0x523` | 电控 → NUC | 串口透传（电机状态） |

### CAN2
上 C 板：
| ID | 方向 | 功能 |
|----|------|------|
| `0x101`~`0x107` | 主 → 从（电控发） | 机械臂 7 路电机 MIT 指令 |
| `0x01`~`0x07` | 从 → 主（电机回） | 机械臂电机反馈 |
| `0x201` | 主 → 从 | 机械臂铰链 M3508 控制 |

下 C 板：
| ID | 方向 | 功能 |
|----|------|------|
| `0x101` / `0x202` | — | 云台 Pitch/Yaw / 图传铰链 |

> 来源：`SAS_Code/Service/service_can.h` `can_msg_id_e` 枚举

---

## 双板通信机制

当机器人采用双 C 板方案时（机械臂板 + 底盘/云台板），遥控器仅接入**机械臂板**，底盘/云台所需的操控信号通过 CAN1 转发。

帧格式 `betweenTwoSTM_t`（见 `board_communication.h`）：

| 字段 | 类型 | 说明 |
|------|------|------|
| `robotMode` | `uint8_t` | 当前机器人模式 |
| `switch_A/B` | `uint8_t` | 遥控器拨杆 SA/SB 状态 |
| `rc_ch[4]` | `int16_t[4]` | 遥控器 4 个通道原始值 |
| `keyboard_value` | `uint16_t` | 键盘按键位掩码 |
| `chassisOrArm` | `uint8_t` | 当前控制对象（底盘/机械臂隔离） |
| `whetherKeyChange` | `uint8_t` | 键鼠信号是否发生变化 |
| `mouseX/Y` | `int16_t` | 鼠标增量 |

打包拆包接口：
- `pack_board_comm_data()` — 机械臂板打包，分 3 帧发送
- `unpack_board_comm_data()` — 底盘/云台板按帧 ID 解包

---

## NUC 上位机通信

通信介质：**CAN1**（通过串口透传桥接，实物走串口到 CAN 转换器）

### 电控 → NUC：关节角上报

帧 ID `0x210`（两帧，`state=0` 发关节 1/2/3，`state=1` 发关节 4/5/6）

帧格式 `SerialArm_joints_taug_formated`（8 字节）：

```
[state(1B)] [reserved(1B)] [joint14(2B)] [joint25(2B)] [joint36(2B)]
```

角度编码：`arm_angle_to_i16()` — 将弧度值映射到 `int16`（`[-π,π]` → `[-32767,32767]`）

### NUC → 电控：IK 关节角指令

帧 ID `0x211`，格式与上报帧相同，由 `arm_q_cmd_on_rx_frame()` 写入缓存，`arm_task` 在 AUTO 模式中调用 `arm_q_cmd_get()` 读取。

时效性保护：`arm_q_cmd_is_fresh(timeout_ms)` 检查指令是否超时（超时后停止执行，防止机械臂飞车）。

### NUC → 电控：重力补偿力矩

帧 ID `0x301`，格式同关节角帧，数值为力矩（N·m），范围 `±50 N·m`，由 `int16` 表示。
