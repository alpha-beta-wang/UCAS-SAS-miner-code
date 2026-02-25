# 配置与调试指南

> 工程机器人电控 — 编译配置、调试宏与常见问题

---

## 目录

- [编译期功能配置](#编译期功能配置)
- [调试宏配置](#调试宏配置)
- [遥控器通道映射](#遥控器通道映射)
- [键盘键位映射](#键盘键位映射)
- [PID 参数调整指导](#pid-参数调整指导)
- [常见问题排查](#常见问题排查)
- [LED 状态指示](#led-状态指示)

---

## 编译期功能配置

所有功能开关集中在 `SAS_Code/robot_config.h`，**修改后须重新编译**。

### 机器人类型选择

```c
#define MINER                // 工程机器人（矿机）配置 — 必须保留
```

### 子功能开关

| 宏定义 | 作用 | 默认 |
|--------|------|------|
| `MINER_GIMBAL_CHASSIS` | 启用底盘 + 云台（注释则纯机械臂模式） | 注释（关闭） |
| `GIMBAL_WITH_IMU` | 云台使用 IMU 姿态控制（需 `MINER_GIMBAL_CHASSIS`） | 注释 |
| `MECANUM_WHEELS` | 启用麦克纳姆轮解算（需 `MINER_GIMBAL_CHASSIS`） | 注释 |
| `MINER_ARM` | 启用机械臂控制 | **开启** |
| `RC_OFFLINE_PROTECT` | 遥控器掉线保护（清零通道 + 重启 DMA） | **开启** |
| `ARM_WITH_NUC` | 启用与 NUC 上位机 CAN 通信 | **开启** |
| `USE_CAN` | 启用算法组 CAN 通信 | **开启** |
| `USE_CUSTOM_UI` | 启用自定义裁判系统 UI | 注释 |
| `USE_POWER_CONTROLLER` | 启用功率控制 | 注释 |
| `USE_SUPER_CAPACITOR` | 启用超级电容模块 | 注释 |

> **注意**：`MINER_GIMBAL_CHASSIS` 与 `MINER_ARM` 逻辑上互斥，同时开启将导致 CAN ID 冲突（`CAN_CHASSIS_ALL_ID = 0x200` 与 `CAN_ARM_LIFTING_ID = 0x201` 处于同一 CAN 总线）。向不同 C 板烧录代码时需开启对应宏定义

---

## 调试宏配置

> 当前项目调试采用 keil debug 功能，此配置暂不使用

调试开关集中在 `SAS_Code/debug_config.h`，**仅影响调试输出，不影响核心控制逻辑**。

### 主要开关

| 宏定义 | 作用 | 备注 |
|--------|------|------|
| `GAME` | 比赛模式（屏蔽所有调试宏） | 比赛前开启 |
| `ZERO_CURRENT_SAFE` | 强制所有电机输出为 0 | 安全调试用 |
| `WITH_REFEREE` | 启用裁判系统 | — |
| `TEST_USART` | 串口回显（调试串口通信） | — |
| `USE_MONITOR` | 系统监控任务 | **默认开启** |
| `OLED_NUC_DECODED` | OLED 显示 NUC 解码信息 | **默认开启** |
| `USE_LED` | LED 状态指示 | **默认开启** |
| `LED_SERVO` | LED 指示舵机/气泵状态 | **默认开启** |

### 零电流安全模式

调试新机械结构时，建议先开启 `ZERO_CURRENT_SAFE` 验证控制逻辑无误后再通电：

```c
#define ZERO_CURRENT_SAFE
#ifdef ZERO_CURRENT_SAFE
    #define ZERO_CURRENT_SAFE_GIMBAL
    #define ZERO_CURRENT_SAFE_CHASSIS
    // ... 可选择性屏蔽各轴
#endif
```

### STM Studio 变量监控宏

适用于使用 STM Studio 实时采样内存变量的调试场景。取消注释对应宏后，相关变量会被提升到全局 debug 变量：

| 宏 | 监控内容 |
|----|---------|
| `STM_STUDIO_RC_BUF` | 遥控器原始缓冲 |
| `STM_STUDIO_CHASSIS_V` | 底盘速度分量 |
| `STM_STUDIO_POWER_CONTROL` | 功率控制变量 |
| `STM_STUDIO_CAN_SEND` | CAN 发送帧内容 |

---

## 遥控器通道映射

`robot_config.h` 中定义，通道编号对应 `remote_control_t.rc.ch[n]`。

| 宏名 | 通道 | 物理操作 |
|------|------|---------|
| `HANDLE_LEFT_LR` | ch[2] | 左摇杆左右 |
| `HANDLE_LEFT_BF` | ch[3] | 左摇杆前后 |
| `HANDLE_RIGHT_LR` | ch[0] | 右摇杆左右 |
| `HANDLE_RIGHT_BF` | ch[1] | 右摇杆前后 |
| `SWITCH_SA` | ch[5] | 左侧两档拨杆 SA |
| `SWITCH_SB` | ch[7] | 左侧三档拨杆 SB |
| `SWITCH_SC` | ch[6] | 右侧三档拨杆 SC |
| `SWITCH_SD` | ch[4] | 右侧两档拨杆 SD |


## PID 参数调整指导

### 达妙电机 MIT 模式 KP / KD

MIT 模式中 KP / KD 决定位置响应刚度与阻尼：

$$\tau = K_p \cdot (q_{ref} - q) + K_d \cdot (\dot{q}_{ref} - \dot{q}) + \tau_{ff}$$

- **KP 过大**：响应过激，振荡；**KP 过小**：目标跟踪迟钝，重力导致下垂
- **KD 过大**：高频抖动；**KD 过小**：超调，欠阻尼

调整建议（以 DM4310 为例）：

1. 先令 KP=0、KD=0，只加前馈力矩（τ_ff），补偿重力
2. 逐步增大 KP（从 0.5 开始），直到能抵抗手动推力
3. 在 KP 基础上增大 KD（从 0.1 开始），抑制振荡
4. 若存在稳态误差，启用 KI 积分（通常保持较小值，配合积分泄放）

### 铰链 M3508 速度环 PID

| 参数 | 起始值 | 调整方向 |
|------|--------|---------|
| KP（`M3508_HINGE_ARM_MOTOR_SPEED_PID_KP`） | 7.0 | 响应慢则增大 |
| KI（`M3508_HINGE_ARM_MOTOR_SPEED_PID_KI`） | 0.3 | 稳态误差大则增大 |
| KD（`M3508_HINGE_ARM_MOTOR_SPEED_PID_KD`） | 0.8 | 振荡则增大 |

---

## 问题排查与解决

### 1. 机械臂上电后无响应 / 不使能

- 检查 can2 接线
- 尝试 reset C 板
- **检查 can 线线序**：注意达妙电机的 can 线序为同向！！！
- 检查机械臂电机线与接口是否正常（曾出现接触不良，主要原因为电机接口松动

### 2. 机械臂电机异常失能

- 电机通信错误在 can 总线上累积，会触发保护，造成总线关闭，需在 can 初始化配置（src/can.c）中确认hcan1 和 hcan2 的 **AutoBusOff 和 AutoRetransmission 配置为 ENABLE**
- 代码中有重新使能逻辑：每 0.2s 检查电机状态和温度，失能且温度正常则**重新使能**
- 若仍出现失能，可能是电机过温或故障，可查看电机返回的错误码，对照手册查询含义

### 3. 编译报错：`pid.h` 重定义

- 直接包含了 `motor_ctrl.h` 而非通过 `sasml_bridge.h`，修改如下：
  ```c
  // 改为
  #include "sasml_bridge.h"
  ```

### 4. 达妙电机接收控制指令后不运动 / 行为异常（如抖动）

- 检查电机 **id** 是否配置正确（使用达妙调试助手
- 可能使用了配置有误的调试助手向电机写了数据（如改电机 id 和控制模式时），造成电机内部控制参数异常，此时需重新进行校准和参数标定（使用调试助手）（注意参数标定时电机会大幅转动，电机已安装在机械臂上时，这种转动会引起机械结构的干涉，**必要时需先拆卸负载载进行此操作**，否则可能引发安全问题或标定不成功
- 电机硬件故障，可使用达妙调试助手的**调试**功能进行排查，直接向电机发送控制指令，看电机是否执行