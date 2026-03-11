#include "arm_task.h"
#include "Module/arm.h"

#ifdef MINER_ARM

static const uint8_t* robotMode;
static arm_mode armMode;                   // 当前机械臂控制模式（DIRECTION/ORIENTATION/STORE等）
static uint8_t controller;                 // 控制器来源：0=遥控器/键盘，1=自定义控制器
uint8_t chassisOrArm;                      // 1=机械臂获得控制权，0=底盘获得控制权（供板间通信使用）
static betweenTwoSTM_t board_tx_data;      // 向底盘板发送的数据帧缓冲
static const RC_ctrl_t* rc_p;              // 遥控器原始通道数据指针
static const remote_control_t* remoteControl_p; // 键鼠遥控数据指针

#ifdef USE_ARM_CUSTOM_CONTROLLER
static const custom_controller_arm_cmd_t* custom_controller_arm_cmd_p; // 自定义控制器指令指针
#endif

/**
 * @brief 将自定义控制器的关节原始值（0~65535）线性映射到角度范围
 *
 * @param raw       控制器原始16位无符号值
 * @param min_angle 对应关节的最小角度限位（rad）
 * @param max_angle 对应关节的最大角度限位（rad）
 * @return 映射后的目标角度（rad）
 */
static fp32 map_custom_controller_joint_raw(uint16_t raw, fp32 min_angle, fp32 max_angle)
{
    const fp32 normalized = (fp32)raw / 65535.0f; // 归一化到 [0, 1]
    return min_angle + (max_angle - min_angle) * normalized;
}

/**
 * @brief 解码自定义控制器的升降方向信号
 *
 * @param signal 控制器上升/下降信号字节
 * @return  1: 上升，-1: 下降，0: 停止
 */
static int8_t decode_custom_controller_hinge_dir(uint8_t signal)
{
    if (signal == CUSTOM_CONTROLLER_HINGE_UP_SIGNAL)
        return 1;
    if (signal == CUSTOM_CONTROLLER_HINGE_DOWN_SIGNAL)
        return -1;
    return 0;
}

/** @brief 锁定所有关节目标位置为当前位置（防止通信中断时关节飘移） */
static void hold_arm_joint_targets(void)
{
    arm_controller().holdJointTargets();
}

/** @brief 发出张开夹爪指令 */
static void gripper_open(void)
{
    arm_controller().openGripper();
}

/** @brief 发出闭合夹爪指令 */
static void gripper_close(void)
{
    arm_controller().closeGripper();
}

/**
 * @brief 施加末端执行器笛卡尔平移控制
 * @param dx_axis x轴位移增量（m/周期）
 * @param dy_axis y轴位移增量（m/周期）
 * @param dz_axis z轴位移增量（m/周期）
 */
static void get_direction_control(fp32 dx_axis, fp32 dy_axis, fp32 dz_axis)
{
    arm_controller().applyDirectionControl(dx_axis, dy_axis, dz_axis);
}

/**
 * @brief 施加末端执行器姿态旋转控制
 * @param yaw  偏航增量（rad/周期）
 * @param pit  俯仰增量（rad/周期）
 * @param roll 横滚增量（rad/周期）
 */
static void get_orientation_control(fp32 yaw, fp32 pit, fp32 roll)
{
    arm_controller().applyOrientationControl(yaw, pit, roll);
}

#ifdef USE_ARM_CUSTOM_CONTROLLER
/**
 * @brief 处理自定义控制器发来的机械臂控制指令
 *
 * 每个控制周期调用一次，完成以下工作：
 *  1. 超时检测：若指令超过 CUSTOM_CONTROLLER_ARM_RX_TIMEOUT_MS 未刷新，
 *     则锁定关节并停止升降，防止失控；
 *  2. 关节角度映射：将6个关节的原始16位值映射到对应限位范围内的目标角度；
 *  3. 夹爪控制：根据信号字节决定张开或闭合；
 *  4. 升降控制：若升降已完成初始化，按方向信号驱动；否则停止。
 */
static void apply_custom_controller_arm_control(void)
{
    // 各关节角度下限（[0]不使用）
    static const fp32 joint_min_limit[7] = {0.0f,
                                            MOTOR_1_MIN_LIMIT_ANGLE,
                                            MOTOR_2_MIN_LIMIT_ANGLE,
                                            MOTOR_3_MIN_LIMIT_ANGLE,
                                            MOTOR_4_MIN_LIMIT_ANGLE,
                                            MOTOR_5_MIN_LIMIT_ANGLE,
                                            MOTOR_6_MIN_LIMIT_ANGLE};
    // 各关节角度上限（[0]不使用）
    static const fp32 joint_max_limit[7] = {0.0f,
                                            MOTOR_1_MAX_LIMIT_ANGLE,
                                            MOTOR_2_MAX_LIMIT_ANGLE,
                                            MOTOR_3_MAX_LIMIT_ANGLE,
                                            MOTOR_4_MAX_LIMIT_ANGLE,
                                            MOTOR_5_MAX_LIMIT_ANGLE,
                                            MOTOR_6_MAX_LIMIT_ANGLE};

    // 超时保护：锁定关节并停止升降
    if (!custom_controller_arm_cmd_is_fresh(CUSTOM_CONTROLLER_ARM_RX_TIMEOUT_MS)) {
        hold_arm_joint_targets();
        arm_controller().stopHinge();
        return;
    }

    // 将原始值映射为目标角度并下发
    for (uint8_t i = 1; i <= 6; i++) {
        const fp32 target = map_custom_controller_joint_raw(custom_controller_arm_cmd_p->joint_raw[i - 1],
                                                            joint_min_limit[i],
                                                            joint_max_limit[i]);
        arm_controller().setJointTarget(i, target);
    }

    // 夹爪控制
    if (custom_controller_arm_cmd_p->gripper_signal == CUSTOM_CONTROLLER_GRIPPER_CLOSE_SIGNAL)
        gripper_close();
    else
        gripper_open();

    // 升降控制（须完成初始化后才允许运动）
    if (arm_controller().isHingeInitialized()) {
        const int8_t hinge_dir = decode_custom_controller_hinge_dir(custom_controller_arm_cmd_p->hinge_signal);
        arm_controller().setHingeTargetVelocity((fp32)hinge_dir * HINGE_ARM_SPD_MAX_RC);
    } else {
        arm_controller().stopHinge();
    }
}
#endif

/**
 * @brief 通过板间CAN向底盘板发送本周期遥控/状态数据
 *
 * 将机器人模式、拨杆位置、键盘值、鼠标偏移、RC原始通道
 * 以及控制权归属（chassisOrArm）打包后发送，
 * 底盘板据此决定底盘/云台的行为。
 */
static void CAN_board_send(void)
{
    board_tx_data.robotMode = *robotMode;
    board_tx_data.switch_A = rc_p->rc.ch[RC_CHASSIS_OR_ARM];
    board_tx_data.switch_B = rc_p->rc.ch[RC_ARM_MODE];
    board_tx_data.keyboard_value = remoteControl_p->keyboard_value;
    board_tx_data.chassisOrArm = chassisOrArm;
    board_tx_data.whetherKeyChange = key_has_changed();
    board_tx_data.rc_ch[0] = rc_p->rc.ch[0];
    board_tx_data.rc_ch[1] = rc_p->rc.ch[1];
    board_tx_data.rc_ch[2] = rc_p->rc.ch[2];
    board_tx_data.rc_ch[3] = rc_p->rc.ch[3];
    board_tx_data.mouseX = remoteControl_p->mouse_x;
    board_tx_data.mouseY = remoteControl_p->mouse_y;

    send_board_comm_data(&board_tx_data); // 发送板间通信帧
}

/**
 * @brief 机械臂控制模块初始化
 *
 * 设置默认控制模式、控制器来源，初始化板间通信链路，
 * 并调用 ArmController::init() 完成电机使能和升降回零。
 */
static void init_arm_ctrls(void)
{
    armMode      = DIRECTION; // 默认进入笛卡尔平移模式
#ifdef USE_ARM_CUSTOM_CONTROLLER
    controller = 1; // 使用专用控制器
#else
    controller = 0; // 使用遥控器/键鼠
#endif
    chassisOrArm = 1; // 默认机械臂拥有控制权

    init_arm_board_link();   // 初始化板间CAN通信
    arm_controller().init(); // 初始化所有电机并启动升降回零
}

/**
 * @brief 执行遥控器触发的存能量单元动作（预留，暂未实现）
 */
static void get_storage(void)
{
}

/**
 * @brief 执行键盘触发的取能量单元动作（预留，暂未实现）
 *
 * @param minePOS  能量单元位置编号（0/1）
 * @param mineMODE 操作模式：1=存入，0=取出
 */
static void get_storage_keyboard(uint8_t minePOS, uint8_t mineMODE)
{
    (void)minePOS;
    (void)mineMODE;
}

/**
 * @brief 解析遥控/键鼠/自定义控制器输入，生成机械臂本周期控制指令
 *
 * 优先级顺序：
 *  1. 机器人无力状态 → 进入掉电保护（锁定关节+停升降）；
 *  2. 自定义控制器模式（USE_ARM_CUSTOM_CONTROLLER）→ 专用解析；
 *  3. 键盘模式（key_has_changed()）→ 解析键值位掩码，切换模式/发送增量指令；
 *  4. 遥控器模式（RC拨杆）→ 映射摇杆通道到笛卡尔/姿态增量指令。
 *
 * 模式说明：
 *  - DIRECTION   : 末端执行器XYZ平移
 *  - ORIENTATION : 末端执行器pitch/yaw/roll旋转
 *  - STORE/STORE_TEM : 存取矿石（预留）
 *  - ARM_NULL    : 机械臂放弃控制权，交予底盘
 */
void get_arm_control_sig(void)
{
    // 经死区处理后的四个摇杆通道值（静态保持，避免遥控器抖动）
    static int16_t left_LR_channel  = 0; // 左摇杆左右
    static int16_t left_BF_channel  = 0; // 左摇杆前后
    static int16_t right_BF_channel = 0; // 右摇杆前后
    static int16_t right_LR_channel = 0; // 右摇杆左右
    static uint8_t minePOS  = 3;         // 能量单元位置（3=未选择）
    static uint8_t mineMODE = 3;         // 操作模式（3=未选择）
    // 键盘按键状态（DIRECTION模式：+x/-x/+y/-y/+z/-z）
    static bool armCtrlKeyDir[6] = {0};
    // 键盘按键状态（ORIENTATION模式：pitch+/pitch-/yaw+/yaw-/roll+/roll-）
    static bool armCtrlKeyOri[6] = {0};
    // 升降键盘按键状态（上/下）
    static bool hingeCtrlKey[2]  = {0};

    // 无力状态：锁定所有目标，停止运动
    if (*robotMode == ROBOT_STATE_POWERLESS) {
        arm_controller().enterPowerless();
        return;
    }

#ifdef USE_ARM_CUSTOM_CONTROLLER
    // 自定义控制器模式：走专用解析分支，不处理遥控器
    if (controller == 1) {
        apply_custom_controller_arm_control();
        return;
    }
#endif

    if (key_has_changed()) {
        // ---- 键盘模式 ----
        static arm_mode lastArmMode = DIRECTION;

        // 模式切换键
        if (remoteControl_p->keyboard_value & MINER_ARM_DIR_MODE) {
            armMode = DIRECTION;   // 切换到平移模式
            chassisOrArm = 1;
        }
        if (remoteControl_p->keyboard_value & MINER_ARM_ORI_MODE) {
            armMode = ORIENTATION; // 切换到姿态旋转模式
            chassisOrArm = 1;
        }
        if (armMode != STORE && (remoteControl_p->keyboard_value & MINER_ARM_STO_MODE)) {
            armMode = STORE_TEM;   // 进入存矿临时状态（等待选择位置）
            chassisOrArm = 1;
            mineMODE = 1;          // 存入模式
        }
        if (armMode != STORE && (remoteControl_p->keyboard_value & MINER_ARM_FET_MODE)) {
            armMode = STORE_TEM;   // 进入取矿临时状态
            chassisOrArm = 1;
            mineMODE = 0;          // 取出模式
        }
        if (remoteControl_p->keyboard_value & CHASSIS_OR_ARM) {
            armMode = ARM_NULL;    // 机械臂放弃控制权
            chassisOrArm = 0;
        }
        // 在 STORE_TEM 状态下选择矿石位置
        if (armMode == STORE_TEM) {
            if (remoteControl_p->keyboard_value & MINER_STO_MODE_1)
                minePOS = 0; // 位置1
            if (remoteControl_p->keyboard_value & MINER_STO_MODE_2)
                minePOS = 1; // 位置2
        }

        // 平移模式：解析XYZ方向键并发送增量指令
        if (armMode == DIRECTION) {
            armCtrlKeyDir[0] = (remoteControl_p->keyboard_value & MINER_ARM_X_FORTH) != 0; // X正
            armCtrlKeyDir[1] = (remoteControl_p->keyboard_value & MINER_ARM_X_BACK)  != 0; // X负
            armCtrlKeyDir[2] = (remoteControl_p->keyboard_value & MINER_ARM_Y_LEFT)  != 0; // Y正
            armCtrlKeyDir[3] = (remoteControl_p->keyboard_value & MINER_ARM_Y_RIGHT) != 0; // Y负
            armCtrlKeyDir[4] = (remoteControl_p->keyboard_value & MINER_ARM_Z_UP)    != 0; // Z正
            armCtrlKeyDir[5] = (remoteControl_p->keyboard_value & MINER_ARM_Z_DOWN)  != 0; // Z负
            get_direction_control((armCtrlKeyDir[0] - armCtrlKeyDir[1]) * TRANSLATION_DELTA_MAX_KEY,
                                  (armCtrlKeyDir[2] - armCtrlKeyDir[3]) * TRANSLATION_DELTA_MAX_KEY,
                                  (armCtrlKeyDir[4] - armCtrlKeyDir[5]) * TRANSLATION_DELTA_MAX_KEY);
        }
        // 姿态模式：解析Pitch/Yaw/Roll方向键并发送增量指令
        if (armMode == ORIENTATION) {
            armCtrlKeyOri[0] = (remoteControl_p->keyboard_value & MINER_ARM_PITCH_UP)   != 0;
            armCtrlKeyOri[1] = (remoteControl_p->keyboard_value & MINER_ARM_PITCH_DOWN) != 0;
            armCtrlKeyOri[2] = (remoteControl_p->keyboard_value & MINER_ARM_YAW_LEFT)   != 0;
            armCtrlKeyOri[3] = (remoteControl_p->keyboard_value & MINER_ARM_YAW_RIGHT)  != 0;
            armCtrlKeyOri[4] = (remoteControl_p->keyboard_value & MINER_ARM_ROLL_POS)   != 0;
            armCtrlKeyOri[5] = (remoteControl_p->keyboard_value & MINER_ARM_ROLL_NEG)   != 0;
            get_orientation_control((armCtrlKeyOri[0] - armCtrlKeyOri[1]) * ORIENTATION_DELTA_MAX_KEY,
                                    (armCtrlKeyOri[2] - armCtrlKeyOri[3]) * ORIENTATION_DELTA_MAX_KEY,
                                    (armCtrlKeyOri[4] - armCtrlKeyOri[5]) * ORIENTATION_DELTA_MAX_KEY);
        }
        // 升降控制（须完成初始化且机械臂持有控制权）
        if (chassisOrArm && arm_controller().isHingeInitialized()) {
            hingeCtrlKey[0] = (remoteControl_p->keyboard_value & HINGE_UP)   != 0;
            hingeCtrlKey[1] = (remoteControl_p->keyboard_value & HINGE_DOWN) != 0;
            arm_controller().setHingeTargetVelocity((hingeCtrlKey[0] - hingeCtrlKey[1]) * HINGE_ARM_DELTA_MAX_KEY);
        }
        // 存取矿石：位置和模式均已选定时执行
        if (armMode == STORE_TEM) {
            if (minePOS != 3 && mineMODE != 3)
                get_storage_keyboard(minePOS, mineMODE);
        }
        // STORE完成后复位选择状态
        if (armMode == STORE) {
            minePOS  = 3;
            mineMODE = 3;
        }
        if (armMode != lastArmMode)
            lastArmMode = armMode;
    } else {
        // ---- 遥控器模式（无键盘输入变化时） ----

        // RC_CHASSIS_OR_ARM 拨杆拨下 → 机械臂获得控制权
        if (switch_is_down(rc_p->rc.ch[RC_CHASSIS_OR_ARM])) {
            // 应用摇杆死区，滤除中立点抖动
            rc_deadband_limit(rc_p->rc.ch[HANDLE_LEFT_LR],  left_LR_channel,  GIMBAL_RC_DEADLINE);
            rc_deadband_limit(rc_p->rc.ch[HANDLE_LEFT_BF],  left_BF_channel,  GIMBAL_RC_DEADLINE);
            rc_deadband_limit(rc_p->rc.ch[HANDLE_RIGHT_BF], right_BF_channel, GIMBAL_RC_DEADLINE);
            rc_deadband_limit(rc_p->rc.ch[HANDLE_RIGHT_LR], right_LR_channel, GIMBAL_RC_DEADLINE);

            if (switch_is_up(rc_p->rc.ch[RC_ARM_MODE])) {
                // RC_ARM_MODE 拨上 → 笛卡尔平移模式
                // 左摇杆BF → X轴，左摇杆LR → Y轴，右摇杆BF → Z轴
                armMode = DIRECTION;
                get_direction_control(left_BF_channel  * TRANSLATION_RC_SEN,
                                      left_LR_channel  * TRANSLATION_RC_SEN,
                                      right_BF_channel * TRANSLATION_RC_SEN);
            } else if (switch_is_mid(rc_p->rc.ch[RC_ARM_MODE])) {
                // RC_ARM_MODE 居中 → 姿态旋转模式
                // 左摇杆LR → Yaw，左摇杆BF → Pitch，右摇杆LR → Roll
                armMode = ORIENTATION;
                get_orientation_control(left_LR_channel  * ORIENTATION_RC_SEN,
                                        left_BF_channel  * ORIENTATION_RC_SEN,
                                        right_LR_channel * ORIENTATION_RC_SEN);
                // 右摇杆BF同时控制升降（取反与升降方向对应）
                if (arm_controller().isHingeInitialized())
                    arm_controller().setHingeTargetVelocity(-right_BF_channel * HINGE_ARM_RC_SEN);
            } else if (switch_is_down(rc_p->rc.ch[RC_ARM_MODE])) {
                // RC_ARM_MODE 拨下 → 存取矿石模式（预留）
                if (armMode != STORE)
                    get_storage();
            }
        } else if (switch_is_up(rc_p->rc.ch[RC_CHASSIS_OR_ARM]) && switch_is_down(rc_p->rc.ch[RC_ARM_MODE]) &&
                   arm_controller().isHingeInitialized()) {
            // RC_CHASSIS_OR_ARM 拨上 + RC_ARM_MODE 拨下 → 仅升降控制模式
            rc_deadband_limit(rc_p->rc.ch[HANDLE_RIGHT_BF], right_BF_channel, GIMBAL_RC_DEADLINE);
            arm_controller().setHingeTargetVelocity(-right_BF_channel * HINGE_ARM_RC_SEN);
        }
        // 夹爪拨杆控制（独立于模式，任何时候有效）
        if (*robotMode != ROBOT_STATE_POWERLESS) {
            if (switch_is_up(rc_p->rc.ch[RC_GRIPPER])) {
                gripper_open();  // 夹爪张开
            } else if (switch_is_down(rc_p->rc.ch[RC_GRIPPER])) {
                gripper_close(); // 夹爪闭合
            }
        }
    }
}

/**
 * @brief 机械臂 FreeRTOS 任务入口
 *
 * 任务初始化流程：
 *  1. 等待 ARM_TASK_INIT_TIME ms，确保外设（CAN、DMA等）完成初始化；
 *  2. 初始化机械臂控制器和板间通信，完成电机使能与升降回零；
 *  3. 获取全局数据指针（机器人模式、遥控器、自定义控制器）。
 *
 * 主循环（周期 = ARM_TASK_CTRL_TIME ms）：
 *  1. 向底盘板发送遥控/状态数据；
 *  2. 周期性重使能电机（防偶发掉使能）；
 *  3. 解析输入信号，更新目标指令；
 *  4. 执行一个控制步（更新力矩、发送CAN指令）。
 */
void arm_task(void const* pvParameters)
{
    (void)pvParameters; // 未使用任务参数

    osDelay(ARM_TASK_INIT_TIME); // 等待系统其他模块初始化完毕
    init_arm_ctrls();            // 初始化电机、升降、板间通信

    // 获取外部数据源指针
    robotMode       = get_robot_present_mode();
    rc_p            = get_remote_control_point();
    remoteControl_p = get_usart_remote_control_p();
#ifdef USE_ARM_CUSTOM_CONTROLLER
    custom_controller_arm_cmd_p = get_custom_controller_arm_cmd_p();
#endif

    while (1) {
        CAN_board_send();              // 向底盘板同步遥控数据
        arm_controller().reenableMotors(); // 周期性重使能（防掉使能）
        get_arm_control_sig();         // 解析输入，更新控制目标
        arm_controller().controlStep(); // 执行控制步：更新力矩+发送CAN
        osDelay(ARM_TASK_CTRL_TIME);   // 等待下一控制周期
    }
}

#endif
