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
static const official_remote_control_t* officialRemote_p; // 官方遥控器数据指针

#ifdef USE_ARM_CUSTOM_CONTROLLER
static const custom_controller_arm_cmd_t* custom_controller_arm_cmd_p; // 自定义控制器指令指针
static KalmanFilter joint_filters[7] = {KalmanFilter(0.06f, 0.1f),
                                        KalmanFilter(0.06f, 0.1f),
                                        KalmanFilter(0.06f, 0.1f),
                                        KalmanFilter(0.06f, 0.1f),
                                        KalmanFilter(0.06f, 0.1f),
                                        KalmanFilter(0.06f, 0.1f),
                                        KalmanFilter(0.06f, 0.1f)};  // 机械臂关节角目标值卡曼滤波

/**
 * @brief 当前周期自定义控制器是否拥有机械臂控制权
 *
 * 仅当启用了自定义控制器来源（controller==1）且指令在超时窗口内刷新，
 * 才允许其接管机械臂；一旦超时，自动释放给键鼠/遥控器分支。
 */
static bool custom_controller_has_arm_control(void)
{
    if (controller != 1)
        return false;
    return custom_controller_arm_cmd_is_fresh(CUSTOM_CONTROLLER_ARM_RX_TIMEOUT_MS) != 0;
}
#endif

/**
 * @brief 将自定义控制器的关节原始值（0~65535）线性映射到 -π~π 角度范围
 *
 * @param raw       控制器原始16位无符号值
 * @return 映射后的目标角度（rad）
 */
static fp32 map_custom_controller_joint_raw(uint16_t raw)
{
    if (raw <= 32767U) {
        // [0, 2^15-1] -> [0, PI]
        return ((fp32)raw / 32767.0f) * PI;
    }

    // [2^15, 2^16-1] -> [-PI, 0]
    return (((fp32)(raw - 32768U)) / 32767.0f) * PI - PI;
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

/** 
 * @brief 将官方遥控器的拨轮值映射到速度缩放比例，用以乘以基准速度，得到最终的速度控制增量 
 */
static fp32 official_remote_speed_scale(void)
{
    if (officialRemote_p == NULL) {
        return 1.0f;
    }

    return (fp32)officialRemote_p->speed_scale_q100 / 100.0f;
}

/**
 * @brief 计算官方遥控器控制信号量
 */
static void apply_official_remote_arm_control(void)
{
    int16_t left_LR_channel = 0;
    int16_t left_BF_channel = 0;
    int16_t right_BF_channel = 0;
    int16_t right_LR_channel = 0;
    const fp32 speed_scale = official_remote_speed_scale();

    if (officialRemote_p == NULL) {
        hold_arm_joint_targets();
        arm_controller().stopHinge();
        return;
    }

    // 夹爪控制：在拥有控制权且拨杆 C/N 位置时，按下右自定义键闭合夹爪；否则张开
    if (official_remote_get_gripper_toggle_state()) {
        gripper_close();
    } else {
        gripper_open();
    }

    // 若档位切换开关不在 C/N 位置，则认为没有控制权，锁定关节并停止升降
    if (officialRemote_p->switch_position != OFFICIAL_REMOTE_SWITCH_N) {
        armMode = ARM_NULL;
        hold_arm_joint_targets();
        arm_controller().stopHinge();
        return;
    }

    // 摇杆死区处理
    rc_deadband_limit(officialRemote_p->ch[HANDLE_LEFT_LR], left_LR_channel, GIMBAL_RC_DEADLINE);
    rc_deadband_limit(officialRemote_p->ch[HANDLE_LEFT_BF], left_BF_channel, GIMBAL_RC_DEADLINE);
    rc_deadband_limit(officialRemote_p->ch[HANDLE_RIGHT_BF], right_BF_channel, GIMBAL_RC_DEADLINE);
    rc_deadband_limit(officialRemote_p->ch[HANDLE_RIGHT_LR], right_LR_channel, GIMBAL_RC_DEADLINE);

    // 根据档位切换开关位置选择控制模式：C位置为方向控制，N位置为朝向控制
    if (official_remote_get_arm_mode() == OFFICIAL_REMOTE_ARM_MODE_ORIENTATION) {
        armMode = ORIENTATION;
        get_orientation_control(left_LR_channel * ORIENTATION_RC_SEN * speed_scale,
                                -left_BF_channel * ORIENTATION_RC_SEN * speed_scale,
                                right_LR_channel * ORIENTATION_RC_SEN * speed_scale);
    } else {
        armMode = DIRECTION;
        get_direction_control(-left_BF_channel * TRANSLATION_RC_SEN * speed_scale,
                              -left_LR_channel * TRANSLATION_RC_SEN * speed_scale,
                              -right_LR_channel * TRANSLATION_RC_SEN * speed_scale);
    }

    // N档按住左自定义键：右摇杆前后控制机械臂铰链升降；否则停止铰链
    if (arm_controller().isHingeInitialized() && officialRemote_p->custom_button_left_down) {
        arm_controller().setHingeTargetVelocity(right_BF_channel * HINGE_ARM_RC_SEN * speed_scale);
    } else {
        arm_controller().stopHinge();
    }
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

    // 将原始值映射为目标角度并下发
    for (uint8_t i = 1; i <= 6; i++) {
        const fp32 target = map_custom_controller_joint_raw(custom_controller_arm_cmd_p->joint_raw[i - 1]);
        const fp32 filtered_target = joint_filters[i].update(target);
        if(i != 3) arm_controller().setJointTarget(i, filtered_target);
    }

    // 夹爪控制
    // if (custom_controller_arm_cmd_p->gripper_signal == CUSTOM_CONTROLLER_GRIPPER_CLOSE_SIGNAL)
    //     gripper_close();
    // else
    //     gripper_open();

    // 升降控制（须完成初始化后才允许运动）
    // if (arm_controller().isHingeInitialized()) {
    //     const int8_t hinge_dir = decode_custom_controller_hinge_dir(custom_controller_arm_cmd_p->hinge_signal);
    //     arm_controller().setHingeTargetVelocity((fp32)hinge_dir * HINGE_ARM_SPD_MAX_RC);
    // } else {
    //     arm_controller().stopHinge();
    // }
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
    board_tx_data.official_has_control = official_remote_has_control();
    board_tx_data.official_switch_position =
        (officialRemote_p != NULL) ? officialRemote_p->switch_position : OFFICIAL_REMOTE_SWITCH_S;
    board_tx_data.official_speed_scale =
        (officialRemote_p != NULL) ? officialRemote_p->speed_scale_q100 : 100;
    board_tx_data.official_chassis_mode = official_remote_get_chassis_mode();
    board_tx_data.official_custom_button_left_down =
        (officialRemote_p != NULL) ? officialRemote_p->custom_button_left_down : 0;
    board_tx_data.official_custom_button_right_down =
        (officialRemote_p != NULL) ? officialRemote_p->custom_button_right_down : 0;
    board_tx_data.official_rc_ch[0] = (officialRemote_p != NULL) ? officialRemote_p->ch[0] : 0;
    board_tx_data.official_rc_ch[1] = (officialRemote_p != NULL) ? officialRemote_p->ch[1] : 0;
    board_tx_data.official_rc_ch[2] = (officialRemote_p != NULL) ? officialRemote_p->ch[2] : 0;
    board_tx_data.official_rc_ch[3] = (officialRemote_p != NULL) ? officialRemote_p->ch[3] : 0;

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
    controller = 1; // 使用自定义控制器
#else
    controller = 0; // 使用遥控器/键鼠
#endif
    chassisOrArm = 1; // 默认机械臂拥有控制权

    init_arm_board_link();   // 初始化板间CAN通信
    arm_controller().init(); // 初始化所有电机并启动升降回零
}

// ==================== 机械臂自动演示 ====================
// 自动演示模式下，机械臂会执行固定轨迹展示机械臂功能
// 触发方式：遥控器 switch A 下拨 + switch B 下拨
// 演示完成前机械臂不响应任何控制器的控制，遥控器 switch D 进入无力可强行退出演示模式并清除状态机状态

// 演示各阶段持续周期数（每周期 = ARM_TASK_CTRL_TIME ms = 2ms，总时长约 5.4s）
#define ARM_DEMO_HINGE_UP_CYCLES 45        // 铰链上升  500ms
#define ARM_DEMO_JOINTS_FORWARD_CYCLES 80  // 关节正向 1200ms
#define ARM_DEMO_JOINTS_BACKWARD_CYCLES 80 // 关节反向 1200ms
#define ARM_DEMO_GRIPPER_OPEN_CYCLES 8    // 夹爪张开 1000ms
#define ARM_DEMO_GRIPPER_CLOSE_CYCLES 8   // 夹爪闭合 1000ms
#define ARM_DEMO_HINGE_DOWN_CYCLES 45      // 铰链下降  500ms
#define ARM_DEMO_HINGE_SPEED 9.0f           // 铰链演示速度 rad/s（最大10.0）

// 演示时各关节目标偏移量 rad（正值=正方向运动）
static const fp32 demo_joint_offsets[7] = {
    0.0f,    // [0] 占位
    -0.20f,   // 关节1 (DM10010, 限位 -0.77~0.52)
    -0.64f,   // 关节2 (DM8009,  限位 -1.80~0.06)
    0.95f,   // 关节3 (DM4310,  限位 -2.20~2.65)
    1.12f,   // 关节4 (DM4310,  限位 -1.68~2.65)
    0.75f,   // 关节5 (DM4310,  限位 -3.85~0.96)
    -0.32f    // 关节6 (DM4310,  限位 -0.36~3.43)
};

static const fp32 demo_joint_offsets_stage_2[7] = {
    0.0f,    // [0] 占位
    0.00f,   // 关节1 (DM10010, 限位 -0.77~0.52)
    0.06f,   // 关节2 (DM8009,  限位 -1.80~0.06)
    -1.10f,   // 关节3 (DM4310,  限位 -2.20~2.65)
    -1.12f,   // 关节4 (DM4310,  限位 -1.68~2.65)
    -0.75f,   // 关节5 (DM4310,  限位 -3.85~0.96)
    0.12f    // 关节6 (DM4310,  限位 -0.36~3.43)
};

static arm_demo_state_t demo_state = ARM_DEMO_IDLE; // 演示状态机当前状态
static uint32_t demo_step_ticks = 0;                // 当前阶段已执行周期数
static fp32 demo_start_pos[7] = {0};                // 演示开始时各关节的实际位置

/**
 * @brief 机械臂演示状态机（每个控制周期调用一次）
 *
 * 硬编码轨迹：铰链上升 → 关节正向微动 → 关节反向微动（来回）→ 夹爪张开 → 夹爪闭合 → 铰链下降
 * 由 RC 遥控器 SB 拨杆拨下（STORE 模式）触发，总时长约 5.4s。
 * setJointTarget 自动对目标角度做限位保护，电机速度上限由 init 阶段设定。
 */
static void run_arm_demo(void)
{
    switch (demo_state) {
    case ARM_DEMO_IDLE:
        break;

    case ARM_DEMO_HINGE_UP:
        if (demo_step_ticks == 0) {
            // 记录各关节起始位置，用于后续阶段计算偏移目标
            for (uint8_t i = 1; i <= 6; i++) {
                arm_controller().setJointTarget(i, 0.0f);
                demo_start_pos[i] = arm_controller().getJointPosition(i);
                arm_controller().openGripper();
            }
        }
        arm_controller().setHingeTargetVelocity(ARM_DEMO_HINGE_SPEED);
        if (++demo_step_ticks >= ARM_DEMO_HINGE_UP_CYCLES) {
            demo_step_ticks = 0;
            demo_state = ARM_DEMO_JOINTS_FORWARD;
        }
        break;

    case ARM_DEMO_JOINTS_FORWARD:
        arm_controller().stopHinge();
        if (demo_step_ticks == 0) {
            for (uint8_t i = 1; i <= 6; i++)
                // arm_controller().setJointTarget(i, demo_start_pos[i] + demo_joint_offsets[i]);
                arm_controller().setJointTarget(i, demo_joint_offsets[i]);
        }
        if (++demo_step_ticks >= ARM_DEMO_JOINTS_FORWARD_CYCLES) {
            demo_step_ticks = 0;
            demo_state = ARM_DEMO_JOINTS_BACKWARD;
        }
        break;

    case ARM_DEMO_JOINTS_BACKWARD:
        if (demo_step_ticks == 0) {
            // 反向运动：从起始位置向反方向偏移（来回摆动）
            for (uint8_t i = 1; i <= 6; i++)
                // arm_controller().setJointTarget(i, demo_start_pos[i] + demo_joint_offsets_stage_2[i]);
                arm_controller().setJointTarget(i, demo_joint_offsets_stage_2[i]);
            }
        if (++demo_step_ticks >= ARM_DEMO_JOINTS_BACKWARD_CYCLES) {
            demo_step_ticks = 0;
            // demo_state = ARM_DEMO_GRIPPER_OPEN;
            demo_state = ARM_DEMO_GRIPPER_CLOSE;
        }
        break;

    // case ARM_DEMO_GRIPPER_OPEN:
    //     if (demo_step_ticks == 0)
    //         arm_controller().openGripper();
    //     if (++demo_step_ticks >= ARM_DEMO_GRIPPER_OPEN_CYCLES) {
    //         demo_step_ticks = 0;
    //         demo_state = ARM_DEMO_GRIPPER_CLOSE;
    //     }
    //     break;

    case ARM_DEMO_GRIPPER_CLOSE:
        if (demo_step_ticks == 0)
            arm_controller().closeGripper();
        if (++demo_step_ticks >= ARM_DEMO_GRIPPER_CLOSE_CYCLES) {
            demo_step_ticks = 0;
            demo_state = ARM_DEMO_HINGE_DOWN;
        }
        break;

    case ARM_DEMO_HINGE_DOWN:
        arm_controller().setHingeTargetVelocity(-ARM_DEMO_HINGE_SPEED);
        if (++demo_step_ticks >= ARM_DEMO_HINGE_DOWN_CYCLES) {
            demo_step_ticks = 0;
            demo_state = ARM_DEMO_DONE;
        }
        break;

    case ARM_DEMO_DONE:
        arm_controller().holdJointTargets();
        arm_controller().stopHinge();
        demo_state = ARM_DEMO_IDLE;
        break;
    }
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
 * 优先级：无力保护 > 自定义控制器 > 键鼠模式 > 遥控器模式
 *
 * 键鼠控制逻辑（key_has_changed()==1 时生效）：
 *  【全局，每周期均执行】
 *    Z 长按（≥GRIPPER_LONG_PRESS_TICKS 周期）→ 张开夹爪（防误触）
 *    X 长按（≥GRIPPER_LONG_PRESS_TICKS 周期）→ 闭合夹爪（防误触）
 *  【模式切换】
 *    V  → 底盘模式（chassisOrArm=0），arm_task 锁关节+停铰链，控制权交底盘板
 *    F  → 机械臂平移模式（DIRECTION，chassisOrArm=1）
 *    G  → 机械臂姿态模式（ORIENTATION，chassisOrArm=1）
 *  【底盘模式】
 *    arm_task 不干预关节，键盘值转发到底盘板由其自行处理
 *  【机械臂平移模式 DIRECTION】
 *    W/S=末端±X，A/D=末端±Y，Q/E=末端±Z
 *    SHIFT：精细控制（速度×0.5）
 *    R/C：臂铰链升/降
 *  【机械臂姿态模式 ORIENTATION】
 *    W/S=Pitch±，A/D=Yaw±，Q/E=Roll±
 *    SHIFT：精细控制（速度×0.5）
 *    R/C：臂铰链升/降
 *
 * 遥控器逻辑（key_has_changed()==0 时生效，与原版保持一致）
 */
void get_arm_control_sig(void)
{
    // 经死区处理后的四个摇杆通道值（静态保持，避免遥控器抖动）
    static int16_t left_LR_channel  = 0; // 左摇杆左右
    static int16_t left_BF_channel  = 0; // 左摇杆前后
    static int16_t right_BF_channel = 0; // 右摇杆前后
    static int16_t right_LR_channel = 0; // 右摇杆左右

    // 夹爪长按计数器（每控制周期+1，独立于 key_has_changed()，两键互斥清零）
    static uint32_t gripper_open_ticks  = 0;
    static uint32_t gripper_close_ticks = 0;

    // 无力状态：锁定所有目标，停止运动，复位演示状态
    if (*robotMode == ROBOT_STATE_POWERLESS) {
        arm_controller().enterPowerless();
        demo_state = ARM_DEMO_IDLE;
        return;
    }

    // 演示模式运行中：优先级高于官方遥控器和自定义控制器，阻塞所有其他控制源
    if (demo_state != ARM_DEMO_IDLE) {
        // if (switch_is_down(rc_p->rc.ch[RC_CHASSIS_OR_ARM]) && switch_is_down(rc_p->rc.ch[RC_ARM_MODE])) {
            run_arm_demo();
            return;
        // }
    }

    const uint16_t kv         = remoteControl_p->keyboard_value;
    const bool     key_active = (bool)key_has_changed(); // 1=键鼠模式，0=遥控器模式


    //   全局：夹爪长按检测（任意模式，每周期执行
    //   Z 持续按住 ≥ GRIPPER_LONG_PRESS_TICKS 周期 → 张开
    //   X 持续按住 ≥ GRIPPER_LONG_PRESS_TICKS 周期 → 闭合
    if (key_active) {
        if (kv & MINER_GRIPPER_OPEN_KEY) {
            gripper_open_ticks++;
            gripper_close_ticks = 0;
        } else if (kv & MINER_GRIPPER_CLOSE_KEY) {
            gripper_close_ticks++;
            gripper_open_ticks  = 0;
        } else {
            gripper_open_ticks  = 0;
            gripper_close_ticks = 0;
        }

        if      (gripper_open_ticks  >= GRIPPER_LONG_PRESS_TICKS) gripper_open();
        else if (gripper_close_ticks >= GRIPPER_LONG_PRESS_TICKS) gripper_close();
    } else {
        // 遥控器模式下清零
        gripper_open_ticks  = 0;
        gripper_close_ticks = 0;
    }

    // 键鼠模式
    if (key_active) {
        // 模式切换
        // V：切到底盘模式，机械臂释放控制权
        if (kv & CHASSIS_OR_ARM) {
            armMode      = ARM_NULL;
            chassisOrArm = 0;
        }
        // F：切到（或保持）机械臂平移模式
        if (kv & MINER_ARM_DIR_MODE) {
            armMode      = DIRECTION;
            chassisOrArm = 1;
        }
        // G：切到（或保持）机械臂姿态模式
        if (kv & MINER_ARM_ORI_MODE) {
            armMode      = ORIENTATION;
            chassisOrArm = 1;
        }

        // 底盘模式：arm_task 仅锁关节，控制权全归底盘板
        if (chassisOrArm == 0) {
            hold_arm_joint_targets();
            arm_controller().stopHinge();
            return;
        }

        // 机械臂模式
        // SHIFT：精细控制，速度减半
        const fp32 sp = (kv & MINER_ARM_FINE_CTRL) ? 0.5f : 1.0f;

        if (armMode == DIRECTION) {
            // W/S=末端±X，A/D=末端±Y，Q/E=末端±Z
            get_direction_control(
                (fp32)((int)(bool)(kv & MINER_ARM_X_FORTH) - (int)(bool)(kv & MINER_ARM_X_BACK))  * -TRANSLATION_DELTA_MAX_KEY * sp,
                (fp32)((int)(bool)(kv & MINER_ARM_Y_LEFT)  - (int)(bool)(kv & MINER_ARM_Y_RIGHT)) * TRANSLATION_DELTA_MAX_KEY * sp,
                (fp32)((int)(bool)(kv & MINER_ARM_Z_UP)    - (int)(bool)(kv & MINER_ARM_Z_DOWN))  * -TRANSLATION_DELTA_MAX_KEY * 0.45 * sp);
        } else if (armMode == ORIENTATION) {
            // W/S=Pitch±，A/D=Yaw±，Q/E=Roll±
            get_orientation_control(
                (fp32)((int)(bool)(kv & MINER_ARM_PITCH_UP)   - (int)(bool)(kv & MINER_ARM_PITCH_DOWN)) * ORIENTATION_DELTA_MAX_KEY * sp,
                (fp32)((int)(bool)(kv & MINER_ARM_YAW_LEFT)   - (int)(bool)(kv & MINER_ARM_YAW_RIGHT))  * ORIENTATION_DELTA_MAX_KEY * sp,
                (fp32)((int)(bool)(kv & MINER_ARM_ROLL_POS)   - (int)(bool)(kv & MINER_ARM_ROLL_NEG))   * ORIENTATION_DELTA_MAX_KEY * sp);
        }

        // R/C：机械臂铰链升/降（须完成初始化
        if (arm_controller().isHingeInitialized()) {
            arm_controller().setHingeTargetVelocity(
                (fp32)((int)(bool)(kv & MINER_ARM_HINGE_UP) - (int)(bool)(kv & MINER_ARM_HINGE_DOWN))
                * HINGE_ARM_DELTA_MAX_KEY * sp);
        }
    } else {
        // 遥控器模式（无键盘输入变化时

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
                // RC_ARM_MODE 拨下 → 演示模式
                // 仅在铰链已完成回零初始化且演示空闲时触发
                armMode = STORE;
                demo_state = ARM_DEMO_IDLE;
                if (demo_state == ARM_DEMO_IDLE && arm_controller().isHingeInitialized()) {
                    demo_state = ARM_DEMO_HINGE_UP;
                    demo_step_ticks = 0;
                }
            }
        } else if (switch_is_up(rc_p->rc.ch[RC_CHASSIS_OR_ARM]) && switch_is_down(rc_p->rc.ch[RC_ARM_MODE]) &&
                   arm_controller().isHingeInitialized()) {
            rc_deadband_limit(rc_p->rc.ch[HANDLE_RIGHT_BF], right_BF_channel, GIMBAL_RC_DEADLINE);
            arm_controller().setHingeTargetVelocity(-right_BF_channel * HINGE_ARM_RC_SEN);
        }

        // 夹爪拨杆控制（独立于模式，任何时候有效）
        if (switch_is_up(rc_p->rc.ch[RC_GRIPPER])) {
            gripper_open();  // 夹爪张开
        } else if (switch_is_down(rc_p->rc.ch[RC_GRIPPER])) {
            gripper_close(); // 夹爪闭合
        }
    }

    // 后来信号自动覆盖先来信号，优先级：无力保护 > 自定义控制器 > 键鼠模式 > 遥控器模式
    // 官方遥控器有效时：接管机械臂；切换档位或失去控制权后自动释放给键鼠/遥控器
    if (official_remote_has_control()) {
        apply_official_remote_arm_control();
    }

#ifdef USE_ARM_CUSTOM_CONTROLLER
    // 自定义控制器有效时：接管机械臂；超时后自动释放给键鼠/遥控器
    if (custom_controller_has_arm_control()) {
        apply_custom_controller_arm_control();
    }
#endif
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
    officialRemote_p = get_official_remote_control_p();
#ifdef USE_ARM_CUSTOM_CONTROLLER
    custom_controller_arm_cmd_p = get_custom_controller_arm_cmd_p();
#endif

    while (1) {
        CAN_board_send();              // 向底盘板同步遥控数据
#ifdef MINER_ARM_ERR_AUTO_CLEAR
        arm_controller().clearErr(); // 周期性清除错误标志（预防偶发错误导致的失控
#endif
        arm_controller().reenableMotors(); // 周期性重使能（防掉使能）
        get_arm_control_sig();         // 解析输入，更新控制目标
#ifdef USE_ARM_CUSTOM_CONTROLLER
        // 自定义控制器无效时，清除机械臂关节电机卡曼滤波器状态
        if (!custom_controller_has_arm_control()) {
            for (uint8_t i = 1; i <= 6; i++) {
                joint_filters[i].clear();
            }
        }
#endif
        arm_controller().controlStep(); // 执行控制步：更新力矩+发送CAN
        osDelay(ARM_TASK_CTRL_TIME);   // 等待下一控制周期
    }
}

#endif
