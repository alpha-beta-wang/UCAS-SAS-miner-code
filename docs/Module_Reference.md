# 模块参考文档

> 工程机器人电控 — 各模块接口、参数与使用说明

---

## 目录

- [robot\_total\_mode\_task — 全局模式管理](#robot_total_mode_task)
- [arm\_task — 机械臂控制](#arm_task)
- [chassis\_task — 底盘控制](#chassis_task)
- [gimbal\_task — 云台控制](#gimbal_task)
- [servo\_task — 气泵/舵机](#servo_task)
- [arm\_ik — IK 编解码](#arm_ik)
- [tau\_g — 重力补偿力矩编解码](#tau_g)
- [service\_can — CAN 总线服务](#service_can)
- [board\_communication — 双板通信](#board_communication)
- [SASML 电机控制库](#sasml-电机控制库)

---

## robot_total_mode_task

**文件**：`SAS_Code/robot_total_mode_task.c/h`

### 功能

全局机器人模式仲裁。读取遥控器拨杆 SC 和键盘输入，决定当前机器人状态，供所有控制任务查询。

### 模式枚举

```c
enum robotState_e {
    ROBOT_STATE_POWERLESS,  // 无力：所有电机输出为 0（SD 拨下触发）
    ROBOT_STATE_COMMON,     // 普通：正常遥控/键鼠控制
    ROBOT_STATE_AUTO,       // 自动：接收 NUC IK 指令
    ROBOT_STATE_SPINNER,    // 小陀螺（预留）
};
```

### 对外接口

| 函数 | 说明 |
|------|------|
| `get_robot_present_mode()` | 返回当前模式指针 `uint8_t*` |
| `robot_is_auxiliaryTarget()` | 是否处于辅助瞄准状态 |
| `key_has_changed()` | 键鼠信号是否刚发生变化（防止遥控器覆盖键鼠） |

---

## arm_task

**文件**：`SAS_Code/arm_task.cpp/h`

> 在定义 `MINER_ARM` 时生效

### 功能

工程机器人六自由度机械臂 + 夹爪全部控制逻辑，包含：

- 达妙电机 MIT 控制
- 积分补偿计算 + 来自 NUC 的重力补偿解算（防止重力下垂）
- 夹爪力控（开闭 + 保持力矩斜坡）
- 铰链 M3508 速度环
- 方向模式 / 姿态模式 / 自动取能量单元 / 自动放能量单元
- NUC IK 指令执行（启用 NUC 解算时）

### 关键宏参数

| 宏名 | 默认值 | 说明 |
|------|--------|------|
| `ARM_TASK_CTRL_TIME` | 2 ms | 控制周期 |
| `ARM_TASK_INIT_TIME` | 5000 ms | 上电初始化等待时间 |
| `ARM_MIT_INT_DEADBAND_RAD` | 0.005 rad | 积分补偿死区 |
| `ARM_MIT_INT_LEAK_RATE` | 0.2 /s | 积分泄放速率 |
| `GRIPPER_CLOSE_TORQUE_HIGH` | 6.0 N·m | 夹爪关闭初始力矩 |
| `GRIPPER_CLOSE_TORQUE_HOLD` | 2.0 N·m | 夹爪保持力矩 |
| `GRIPPER_TORQUE_RAMP_RATE` | 30.0 N·m/s | 夹爪力矩爬坡速率 |
| `GRIPPER_STALL_VEL_RAD_S` | 0.05 rad/s | 夹爪到位判断速度阈值 |
| `GRIPPER_STALL_COUNT` | 30 次 | 夹爪到位连续计数 |

### 机械臂尺寸参数（mm）

| 宏名 | 值 | 说明 |
|------|-----|------|
| `ARM_R1` | 122.0 | 连杆 1 长度 |
| `ARM_R2` | 325.0 | 连杆 2 长度 |
| `ARM_R3` | 240.0 | 连杆 3 长度 |
| `ARM_R4` | 66.0 | 连杆 4 长度 |
| `ARM_R5` | 103.25 | 连杆 5 长度 |
| `ARM_H` | 17.3 | 基座高度偏置 |

### 电机控制参数

#### DM4310（关节 3/4/5/6 + 夹爪）

| 参数 | 值 |
|------|-----|
| MIT KP | 2.0 |
| MIT KD | 0.5 |
| MIT KI | 1.0 |
| 最大速度 | 2.0 rad/s |
| 最大力矩 | 10.0 N·m |
| 位置量程 | ±12.5 rad |

#### DM8009（关节 2）

| 参数 | 值 |
|------|-----|
| MIT KP | 15.0 |
| MIT KD | 1.0 |
| MIT KI | 1.0 |
| 最大速度 | 0.5 rad/s |
| 最大力矩 | 54.0 N·m |

#### DM10010（关节 1）

| 参数 | 值 |
|------|-----|
| MIT KP | 55.0 |
| MIT KD | 10.0 |
| MIT KI | 15.0 |
| 最大速度 | 0.5 rad/s |
| 最大力矩 | 200.0 N·m |

#### 铰链 M3508

| 参数 | 值 |
|------|-----|
| 速度环 KP | 7.0 |
| 速度环 KI | 0.3 |
| 速度环 KD | 0.8 |
| 最大输出 | 20000 |
| 最大积分输出 | 5000 |

### 控制输入灵敏度

| 宏名 | 默认值 | 说明 |
|------|--------|------|
| `TRANSLATION_DELTA_MAX_RC` | 0.2 mm/周期 | 遥控器控制末端位移最大增量 |
| `ORIENTATION_DELTA_MAX_RC` | 0.08 rad/周期 | 遥控器控制姿态最大增量 |
| `HINGE_ARM_SPD_MAX_RC` | 500 ECD/周期 | 遥控器控制铰链最大速度 |

---

## chassis_task

**文件**：`SAS_Code/chassis_task.cpp/h`

> 在定义 `MINER_GIMBAL_CHASSIS` 时生效

### 功能

4 轮麦克纳姆轮底盘，M3508 速度环 PID 控制。

### 关键宏参数

| 宏名 | 默认值 | 说明 |
|------|--------|------|
| `CHASSIS_CONTROL_TIME_MS` | 5 ms | 控制周期 |
| `CHASSIS_MAX_SPEED` | 2000 mm/s | 最大平移速度 |
| `CHASSIS_MAX_OMEGA` | 0.5π rad/s | 最大旋转角速度 |
| `CHASSIS_KEYBOARD_SPEED` | 1500 mm/s | 键鼠模式平移速度 |
| `M3508_MOTOR_SPEED_PID_KP` | 150.0 | 底盘电机速度环 KP |
| `CHASSIS_RC_DEADLINE` | 10 | 摇杆死区（低于此值视为 0） |

---

## gimbal_task

**文件**：`SAS_Code/gimbal_task.cpp/h`

> 在定义 `MINER_GIMBAL_CHASSIS` 时生效

### 功能

图传云台 Pitch/Yaw 双轴控制（DM4310 MIT 模式），以及图传铰链上下升降（M3508 速度环）

### 关键宏参数

| 宏名 | 默认值 | 说明 |
|------|--------|------|
| `GIMBAL_TASK_CTRL_TIME` | 2 ms | 控制周期 |
| `PITCH_LIMIT_RAD_MIN/MAX` | -1.0 / 0.8 rad | Pitch 软限位 |
| `YAW_LIMIT_RAD_MIN/MAX` | ±1.57 rad | Yaw 软限位 |
| `DM4310_MOTOR_SPD_MAX` | 4.0 rad/s | 云台电机最大速度 |
| `M3508_HINGE_MOTOR_SPEED_PID_KP` | 120.0 | 图传铰链 KP |
| `SAFE_AUTO_SHIFT_TIME` | 1500 ms | 进入自动模式安全时间窗口 |

---

## servo_task

**文件**：`SAS_Code/servo_task.c/h`

### 功能

控制气泵开闭，及其他舵机动作。由 OLED 接口 `OLED_servo()` 输出当前舵机状态

### 遥控器键位

| 操作 | 遥控器 | 键盘 |
|------|--------|------|
| 气泵开 / 夹爪闭合 | SC 拨杆（小陀螺档） | SHIFT |
| 气泵关 / 夹爪松开 | SC 拨杆（无力档） | — |

---

## arm_ik

**文件**：`SAS_Code/IO/arm_ik.c/h`

### 功能

机械臂末端位姿与关节角的 CAN 帧编解码，供 `arm_task` 与 NUC 上位机之间通信使用

### 核心数据结构

```c
typedef struct {
    fp32 x;     // mm
    fp32 y;     // mm
    fp32 z;     // mm
    fp32 roll;  // rad
    fp32 pitch; // rad
    fp32 yaw;   // rad
} ArmPose;
```

### 主要接口

| 函数 | 说明 |
|------|------|
| `arm_pose_encode(pose, out[8])` | 将末端位姿编码为 8 字节 CAN 数据 |
| `arm_pose_decode(in[8], pose)` | 解码末端位姿 |
| `arm_joints_encode(state, j14, j25, j36, out[8])` | 编码关节角（3 个一组，两帧） |
| `arm_joints_decode(in[8], out)` | 解码关节角帧 |
| `arm_q_cmd_on_rx_frame(data[8])` | 接收 NUC 下发的关节角指令帧，写入缓存 |
| `arm_q_cmd_get(out_q[7])` | 取出拼合后的完整关节角指令 `q[1..6]` |
| `arm_q_cmd_is_fresh(timeout_ms)` | 检查指令是否在 `timeout_ms` 内有效 |
| `arm_q_cmd_clear_available()` | 清除可用标志（已执行后调用） |

### 编码规则

| 数据类型 | 编码函数 | 范围 | 精度 |
|---------|---------|------|------|
| 关节角（大范围）| `arm_angle_to_i16` | `[-π, π]` → `[-32767, 32767]` | ~0.0001 rad |
| 关节角（小范围）| `arm_angle_to_i8` | `[-π, π]` → `[-127, 127]` | ~0.025 rad |
| 末端位置 | `arm_pos_mm_to_i8` | `[0, 700] mm` → `[-127, 127]` | ~2.8 mm |

---

## tau_g

**文件**：`SAS_Code/IO/tau_g.c/h`

### 功能

NUC 下发重力补偿力矩的 CAN 帧编解码。力矩范围 `±50 N·m`，用 `int16` 表示

### 帧格式 `SerialArm_joints_taug_formated`（8 字节）

```
[state(1B)] [reserved(1B)] [joint14(2B)] [joint25(2B)] [joint36(2B)]
state=0: 关节 1/2/3；state=1: 关节 4/5/6
```

### 主要接口

```c
// 力矩值 → int16 编码
int16_t map_tau_to_i16(fp32 tau);   // tau ∈ [-50, 50] N·m

// int16 → 力矩值解码
fp32 map_i16_to_tau(int16_t v);
```

---

## service_can

**文件**：`SAS_Code/Service/service_can.cpp/h`

### 功能

封装 CAN1 / CAN2 的接收回调，管理所有 `can_msg_id_e` 枚举中的帧 ID，为上层任务提供统一的 CAN 接口

### CAN 帧 ID 一览

见 [Architecture.md — CAN 总线规划](Architecture.md#can-总线规划)。

### 使用示例（C++ 层）

```cpp
// 发送 MIT 指令帧给机械臂电机 1
CanFrame frame;
// ... 填充 frame.id = CAN_ARM1_MST_ID, frame.data, frame.dlc
service_can_send(&frame, CAN_CHANNEL_2);
```

---

## board_communication

**文件**：`SAS_Code/Service/board_communication.cpp/h`

### 功能

将遥控器、键鼠、模式信息打包成 `betweenTwoSTM_t`，通过 CAN1 转发给底盘/云台从板

### 初始化

```cpp
// 机械臂板（主板）- 初始化发送链
CanLink* link = init_arm_board_link();

// 底盘/云台板（从板）- 初始化接收链
CanLink* link = init_gimbal_chassis_board_link();
```

### 数据结构 `betweenTwoSTM_t`

见 [Architecture.md — 双板通信机制](Architecture.md#双板通信机制)。

---

## SASML 电机控制库

**目录**：`SASML/`

SASML 是本项目使用的运动控制中间件库

### 主要模块

| 文件/目录 | 说明 |
|----------|------|
| `SASML/Algorithm/pid.h` | PID 控制器（与 `components/controller/pid.h` 区分，通过桥接头文件避免冲突） |
| `SASML/Module/motor_ctrl.h` | 电机控制统一接口 |
| `SASML/Module/motor_damiao.h` | 达妙系列电机（MIT 模式）驱动 |
| `SASML/Module/motor_dji.h` | 大疆电机（M3508/M2006 等）驱动 |
| `SASML/Drivers/` | CAN / UART 驱动适配层 |
| `SASML/Utils/` | 数学工具（滤波器、限幅等） |

### 桥接引入方式

> 凡需要在 C++ 文件中使用 `motor_ctrl` 或 SASML PID，必须包含 `sasml_bridge.h`，
> 而非直接 `#include "pid.h"`，以避免与 `components/controller/pid.h` 产生命名冲突。

```cpp
// 正确
#include "sasml_bridge.h"

// 错误（会引起 pid.h 重定义冲突）
// #include "motor_ctrl.h"
```

### 达妙电机 MIT 模式简介

MIT 模式通过 `(Kp, Kd, KFF_pos, KFF_vel, T_ff)` 五个参数实现位置+速度+力矩的复合控制：

$$\tau = K_p \cdot (q_{ref} - q) + K_d \cdot (\dot{q}_{ref} - \dot{q}) + \tau_{ff}$$

本项目在此基础上叠加了**外部积分补偿**（消除重力引起的稳态误差）和 NUC 下发的**重力补偿力矩**

关于达妙电机的控制，详见官方在线文档：
[达妙电机上手流程(二)-使用开发板控制电机](https://gl1po2nscb.feishu.cn/wiki/VYrlwHI7liHzXIkx0s0cUOVdnzb)

其他达妙相关文档与该文档同处一在线知识库，这里不再一一索引，可通过该文左侧边栏目录自行查看
