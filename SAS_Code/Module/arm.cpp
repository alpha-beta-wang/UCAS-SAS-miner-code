#include "Module/arm.h"

#include "tau_g.h" // 重力补偿力矩接口

#ifdef MINER_ARM

/* 调试用全局状态数组，记录各关节错误码、使能结果及CAN发送结果 */
uint8_t err[7] = {0};                               // 各关节错误码（预留）
uint8_t enableArm_NOT_HAL_OK[7] = {2, 2, 2, 2, 2, 2, 2}; // 使能指令HAL返回值（2=未执行）
uint8_t can_cmd_HAL_OK[7] = {2, 2, 2, 2, 2, 2, 2};        // CAN发送指令HAL返回值（2=未执行）

// namespace {
DMMotor arm_motor[8] = {
    DMMotor(0, 0, &hcan2, MotorType::DM10010),
    DMMotor(CAN_ARM1_MST_ID, CAN_ARM1_SLV_ID, &hcan2, MotorType::DM10010),
    DMMotor(CAN_ARM2_MST_ID, CAN_ARM2_SLV_ID, &hcan2, MotorType::DM8009),
    DMMotor(CAN_ARM3_MST_ID, CAN_ARM3_SLV_ID, &hcan2, MotorType::DM4310),
    DMMotor(CAN_ARM4_MST_ID, CAN_ARM4_SLV_ID, &hcan2, MotorType::DM4310),
    DMMotor(CAN_ARM5_MST_ID, CAN_ARM5_SLV_ID, &hcan2, MotorType::DM4310),
    DMMotor(CAN_ARM6_MST_ID, CAN_ARM6_SLV_ID, &hcan2, MotorType::DM4310),
    DMMotor(CAN_ARM_GRIPPER_MST_ID, CAN_ARM_GRIPPER_SLV_ID, &hcan2, MotorType::DM4310),
};

DJIMotor hinge_motor(CAN_ARM_LIFTING_ID - 0x200, &hcan2, MotorType::DJI_C620);
Pid speed_pid(PidMode::Position, M3508_HINGE_ARM_MOTOR_SPEED_PID_KP, 
    M3508_HINGE_ARM_MOTOR_SPEED_PID_KI, M3508_HINGE_ARM_MOTOR_SPEED_PID_KD, 
    HINGE_VOLT_MAX_OUT, HINGE_VOLT_MAX_IOUT);
DJISpeedCtrl speed_ctrl(&hinge_motor, speed_pid);
// }  // namespace

/**
 * @brief ArmController 构造函数
 *
 * 初始化所有关节电机（arm_motor_[0] 为占位，[1]~[6] 为关节电机，[7] 为夹爪电机），
 * 升降电机、速度PID及速度控制器，以及各状态变量。
 */
ArmController::ArmController()
    : is_hinge_init_(0),       // 升降铰链未完成初始化
      gripper_cmd_(GRIPPER_CMD_NONE), // 夹爪指令：无
      gripper_torque_target_(0.0f),   // 夹爪目标力矩
      gripper_torque_cmd_(0.0f),      // 夹爪实际输出力矩（斜坡限速后）
      gripper_stall_cnt_(0),   // 夹爪堵转计数
      gripper_hold_(0),        // 夹爪是否处于保持抓取状态
      reenable_count_(0),      // 周期性重使能计数
      hinge_init_switch_(0),   // 升降初始化状态机
      hinge_wait_(0),          // 升降初始化等待计数
      hinge_stop_count_(0),    // 升降静止帧计数
      nuc_send_div_(0)         // 向NUC发送数据的分频计数
{
    // 清零 MIT 积分状态、上次积分力矩及关节角度增量
    memset(&gripper_pos_, 0, sizeof(gripper_pos_));
    memset(mit_integral_state_, 0, sizeof(mit_integral_state_));
    memset(last_mit_int_tor_, 0, sizeof(last_mit_int_tor_));
    memset(deltaAngle_, 0, sizeof(deltaAngle_));
}

/**
 * @brief 单例（Singleton）访问函数，获取 ArmController 全局单例
 *
 * 利用局部静态变量特性， ArmController 实例第一次调用时构造，之后复用同一对象，程序生命周期内不会销毁
 * 返回引用，外部通过 arm_controller().init() / arm_controller().controlStep() 等方式访问这个唯一实例
 * 相比全局变量，这种写法可以避免静态初始化顺序问题（Static Initialization Order Fiasco），确保对象在第一次使用时才被构造
 */
ArmController& arm_controller()
{
    static ArmController controller;
    return controller;
}

/** @brief 将浮点数 v 限制在 [v_min, v_max] 范围内 */
fp32 ArmController::clampF32(fp32 v, fp32 v_min, fp32 v_max)
{
    if (v < v_min)
        return v_min;
    if (v > v_max)
        return v_max;
    return v;
}

/** @brief 将角度 v 归一化到 (-π, π] 范围 */
fp32 ArmController::wrapPi(fp32 v)
{
    while (v > PI)
        v -= 2.0f * PI;
    while (v < -PI)
        v += 2.0f * PI;
    return v;
}

/** @brief 返回指定关节（1~6）使用的的控制模式（并非通过真实读取控制模式，可用于模式切换 */
DMControlMode ArmController::getJointControlMode(uint8_t joint) const
{
#ifdef MINER_ARM_1_TO_6_USE_POS_VEL
    if (joint >= 1 && joint <= 6)
        return DMControlMode::DMControlMode_POS_VEL;
#else
    (void)joint;
#endif
    return DMControlMode::DMControlMode_MIT;
}

/** @brief 返回指定关节（1~6）的最小角度限位（rad） */
fp32 ArmController::jointMinLimit(uint8_t joint) const
{
    switch (joint) {
        case 1:
            return MOTOR_1_MIN_LIMIT_ANGLE;
        case 2:
            return MOTOR_2_MIN_LIMIT_ANGLE;
        case 3:
            return MOTOR_3_MIN_LIMIT_ANGLE;
        case 4:
            return MOTOR_4_MIN_LIMIT_ANGLE;
        case 5:
            return MOTOR_5_MIN_LIMIT_ANGLE;
        case 6:
            return MOTOR_6_MIN_LIMIT_ANGLE;
        default:
            return 0.0f;
    }
}

/** @brief 返回指定关节（1~6）的最大角度限位（rad） */
fp32 ArmController::jointMaxLimit(uint8_t joint) const
{
    switch (joint) {
        case 1:
            return MOTOR_1_MAX_LIMIT_ANGLE;
        case 2:
            return MOTOR_2_MAX_LIMIT_ANGLE;
        case 3:
            return MOTOR_3_MAX_LIMIT_ANGLE;
        case 4:
            return MOTOR_4_MAX_LIMIT_ANGLE;
        case 5:
            return MOTOR_5_MAX_LIMIT_ANGLE;
        case 6:
            return MOTOR_6_MAX_LIMIT_ANGLE;
        default:
            return 0.0f;
    }
}

/** @brief 返回指定关节（1~6）位置速度模式下的速度限位 */
fp32 ArmController::getJointPosVelLimit(uint8_t joint) const
{
    switch (joint) {
        case 1:
            return DM10010_MOTOR_SPD_MAX;
        case 2:
            return DM8009_MOTOR_SPD_MAX;
        case 3:
        case 4:
        case 5:
        case 6:
            return DM4310_MOTOR_SPD_MAX;
        default:
            return 0.0f;
    }
}

/**
 * @brief 通过 CAN1 向 NUC 发送六个关节的当前角度
 *
 * 分两帧发送：第一帧包含关节1~3，第二帧包含关节4~6，
 * 均封装在 CAN_ARM_TAUG_POS_ID 帧中。
 */
void ArmController::sendArmAnglesToNuc()
{
    CanFrame frame;
    uint8_t payload[8];

    frame.id = CAN_ARM_TAUG_POS_ID;
    frame.len = 8;

    // 第一帧：关节1~3 角度
    arm_joints_encode(0,
                      arm_motor[1].getPosition(),
                      arm_motor[2].getPosition(),
                      arm_motor[3].getPosition(),
                      payload);
    memcpy(frame.data, payload, sizeof(payload));
    CANx_SendData(&hcan1, frame);

    // 第二帧：关节4~6 角度
    arm_joints_encode(1,
                      arm_motor[4].getPosition(),
                      arm_motor[5].getPosition(),
                      arm_motor[6].getPosition(),
                      payload);
    memcpy(frame.data, payload, sizeof(payload));
    CANx_SendData(&hcan1, frame);
}

/**
 * @brief 通过 CAN1 向 NUC 发送末端执行器的目标位姿
 *
 * 将 wantedPos（x/y/z/pitch/yaw/roll）编码后封装到
 * CAN_ARM_IK_POSE_ID 帧中发送，供 NUC 进行逆运动学求解。
 */
void ArmController::sendArmPoseToNuc()
{
    CanFrame frame;
    uint8_t payload[8];

    frame.id = CAN_ARM_IK_POSE_ID;
    frame.len = 8;
    arm_pose_encode(&gripper_pos_.wantedPos, payload);
    memcpy(frame.data, payload, sizeof(payload));
    CANx_SendData(&hcan1, frame);
}

/**
 * @brief 升降铰链初始化状态机
 *
 * 逻辑：先等待电机启动（hinge_wait_ > 80），
 * 检测到电机从运动到静止（速度降为0），或持续静止超过10帧，
 * 即认为触碰到机械限位，完成初始化，停止电机并置 is_hinge_init_ = 1。
 */
void ArmController::updateHingeInitState()
{
    fp32 now_hinge_speed = 0.0f;
    // 应用死区，过滤微小速度抖动
    deadband_limit(hinge_motor.getVelocity(), now_hinge_speed, HINGE_MOTOR_SPEED_DEADLINE);
    now_hinge_speed = fabsf(now_hinge_speed);
    hinge_wait_++;
    if (hinge_wait_ > 80) { // 等待足够帧数后开始检测
        // 状态0：检测到电机开始运动
        if (hinge_init_switch_ == 0 && now_hinge_speed > HINGE_MOTOR_SPEED_DEADLINE)
            hinge_init_switch_ = 1;
        // 状态1：检测到电机速度降为0（触碰限位）
        else if (hinge_init_switch_ == 1 && now_hinge_speed == 0.0f) {
            hinge_init_switch_ = 0;
            is_hinge_init_ = 1;
            hinge_motor.setTargetVelocity(0.0f);
            hinge_wait_ = 0;
        }

        // 备用检测：连续静止超过10帧也视为初始化完成
        if (now_hinge_speed < HINGE_MOTOR_SPEED_DEADLINE)
            hinge_stop_count_++;
        else
            hinge_stop_count_ = 0;

        if (hinge_stop_count_ > 10) {
            hinge_init_switch_ = 0;
            is_hinge_init_ = 1;
            hinge_motor.setTargetVelocity(0.0f);
            hinge_wait_ = 0;
        }
    }
}

/**
 * @brief 执行升降铰链电机控制
 *
 * 更新速度PID输出，并通过 CAN2 向大疆电机发送控制指令。
 */
void ArmController::cmdHingeMotor()
{
    speed_ctrl.update();                     // 更新速度PID
    djiMotorControl(&hcan2, &hinge_motor);   // 发送CAN控制指令
    osDelay(1); // 延时，避免 can 信箱溢出
}

/** @brief 发出张开夹爪指令 */
void ArmController::openGripper()
{
    gripper_cmd_ = GRIPPER_CMD_OPEN;
}

/** @brief 发出闭合夹爪指令 */
void ArmController::closeGripper()
{
    gripper_cmd_ = GRIPPER_CMD_CLOSE;
}

/**
 * @brief 更新夹爪电机力矩
 *
 * - 张开：清除堵转状态，施加正向力矩使夹爪展开。
 * - 闭合：检测堵转（速度持续低于阈值），堵转后切换为保持力矩；
 *         采用斜坡（ramp）方式限制力矩变化速率，
 *         防止电流突变损坏电机或夹持物。
 */
void ArmController::updateGripperTorque()
{
    static GripperCmd lastCmd = GRIPPER_CMD_NONE;

    if (!gripper_hold_) {
            // 检测夹爪到位：速度低于阈值则累积计数
            if (fabsf(arm_motor[7].getVelocity()) < GRIPPER_STALL_VEL_RAD_S)
                gripper_stall_cnt_++;
            else
                gripper_stall_cnt_ = 0;

            // 连续到位帧数超过阈值，进入保持模式
            if (gripper_stall_cnt_ >= GRIPPER_STALL_COUNT)
                gripper_hold_ = 1;
    }

    if (gripper_cmd_ == GRIPPER_CMD_OPEN) {
        if (lastCmd != GRIPPER_CMD_OPEN) {
            gripper_hold_ = 0;           // 清除保持状态
            gripper_stall_cnt_ = 0;      // 清除堵转计数
        }
        gripper_torque_target_ = gripper_hold_ ? GRIPPER_OPEN_TORQUE_HOLD : GRIPPER_OPEN_TORQUE_HIGH;

    } else if (gripper_cmd_ == GRIPPER_CMD_CLOSE) {

        if (lastCmd != GRIPPER_CMD_CLOSE) {
            gripper_hold_ = 0;           // 清除保持状态
            gripper_stall_cnt_ = 0;      // 清除堵转计数
        }
        // 保持模式用较小力矩维持抓取（防止电机过温），否则用大力矩迅速闭合
        gripper_torque_target_ = gripper_hold_ ? -GRIPPER_CLOSE_TORQUE_HOLD : -GRIPPER_CLOSE_TORQUE_HIGH;
    }

    // 对力矩目标值进行斜坡限速，每帧最大变化量 = ramp_rate * dt
    // const fp32 max_step = GRIPPER_TORQUE_RAMP_RATE * ARM_TASK_CTRL_PERIOD_S;
    // fp32 delta = gripper_torque_target_ - gripper_torque_cmd_;
    // if (delta > max_step)
    //     delta = max_step;
    // else if (delta < -max_step)
    //     delta = -max_step;
    // gripper_torque_cmd_ += delta;

    // arm_motor[7].setTargetTorque(gripper_torque_cmd_);
    arm_motor[7].setTargetTorque(gripper_torque_target_);
}

/**
 * @brief 将 NUC 下发的关节角度指令应用到各关节目标位置
 *
 * 仅在 ARM_WITH_NUC 模式下有效。
 * 若 NUC 指令存在且在 100ms 内刷新，则更新各关节目标角；
 * 否则保持当前位置（防止通信中断时关节失控）。
 */
void ArmController::applyQCmdToTargets()
{
#ifdef ARM_WITH_NUC
    fp32 q_cmd[7];
    if (arm_q_cmd_is_available() && arm_q_cmd_is_fresh(100)) {
        arm_q_cmd_get(q_cmd);
        for (uint8_t i = 1; i <= 6; i++)
            setJointTarget(i, q_cmd[i]); // 应用关节角度指令（含限位保护）
    } else {
        holdJointTargets(); // 通信超时：锁定当前位置
    }
#endif
}

/**
 * @brief 更新各关节 MIT 控制模式下的位置积分力矩
 *
 * 在 MIT 控制中，位置误差积分可补偿静态重力偏差。
 * 特性：
 *  - 死区（deadband）：误差小于阈值时积分衰减，防止积分漂移；
 *  - 泄漏（leak）：积分项以 leak_rate 速率指数衰减，限制积分累积；
 *  - 饱和保护：力矩饱和且误差方向与力矩方向相同时，停止积分累积；
 *  - 积分限幅：积分产生的力矩不超过允许的最大值及当前力矩余量。
 */
void ArmController::updateMitIntegral()
{
    const fp32 dt = ARM_TASK_CTRL_PERIOD_S;
    const fp32 deadband = ARM_MIT_INT_DEADBAND_RAD; // 积分死区（rad）
    const fp32 leak_rate = ARM_MIT_INT_LEAK_RATE;   // 积分泄漏率

    // 各关节电机额定最大力矩（[0]未使用）
    static const fp32 TMAX[7] = {
        0.0f,
        DM10010_MOTOR_TMAX,
        DM8009_MOTOR_TMAX,
        DM4310_MOTOR_TMAX,
        DM4310_MOTOR_TMAX,
        DM4310_MOTOR_TMAX,
        DM4310_MOTOR_TMAX,
    };

    for (uint8_t i = 1; i <= 6; i++) {
        mit_integral_state_[i].mit_int_tor = 0.0f;

        if (mit_integral_state_[i].mit_ki <= 0.0f || !mit_integral_state_[i].enabled ||
            arm_motor[i].getControlMode() != DMControlMode::DMControlMode_MIT) {
            mit_integral_state_[i].mit_int = 0.0f;
            last_mit_int_tor_[i] = 0.0f;
            continue;
        }

        fp32 error = arm_motor[i].getTargetPosition() - arm_motor[i].getPosition();

        fp32 decay = 1.0f;
        if (leak_rate > 0.0f) {
            decay = 1.0f - leak_rate * dt;
            if (decay < 0.0f)
                decay = 0.0f;
        }

        if (deadband > 0.0f && fabsf(error) < deadband) {
            if (leak_rate > 0.0f)
                mit_integral_state_[i].mit_int *= decay;
        } else {
            fp32 torque_i = mit_integral_state_[i].mit_int * mit_integral_state_[i].mit_ki;
            fp32 torque_total = arm_motor[i].getTargetTorque() + torque_i;
            uint8_t saturated = (fabsf(torque_total) >= TMAX[i]);
            if (!saturated || (error * torque_total) <= 0.0f)
                mit_integral_state_[i].mit_int += error * dt;
            else if (leak_rate > 0.0f)
                mit_integral_state_[i].mit_int *= decay;
        }

        fp32 torque_limit = (mit_integral_state_[i].mit_int_limit > 0.0f) ? mit_integral_state_[i].mit_int_limit : TMAX[i];
        if (torque_limit > TMAX[i])
            torque_limit = TMAX[i];
        fp32 headroom = TMAX[i] - fabsf(arm_motor[i].getTargetTorque());
        if (headroom < 0.0f)
            headroom = 0.0f;
        if (torque_limit > headroom)
            torque_limit = headroom;
        if (torque_limit <= 0.0f) {
            mit_integral_state_[i].mit_int = 0.0f;
            continue;
        }

        fp32 max_int = torque_limit / mit_integral_state_[i].mit_ki;
        limit_angle(mit_integral_state_[i].mit_int, mit_integral_state_[i].mit_int, -max_int, max_int);
        mit_integral_state_[i].mit_int_tor = mit_integral_state_[i].mit_int * mit_integral_state_[i].mit_ki;
    }
}

/**
 * @brief 仅应用 MIT 积分力矩（不叠加重力补偿）
 *
 * 从当前目标力矩中减去上一帧积分力矩，再加入本帧新积分力矩，
 * 实现积分力矩的平滑更新，避免重复叠加。
 */
void ArmController::applyMitTorqueOnly()
{
    for (uint8_t i = 1; i <= 6; i++) {
        fp32 current_torque = arm_motor[i].getTargetTorque();
        fp32 base_torque = current_torque - last_mit_int_tor_[i]; // 去除旧积分力矩
        arm_motor[i].setTargetTorque(base_torque + mit_integral_state_[i].mit_int_tor); // 叠加新积分力矩
        last_mit_int_tor_[i] = mit_integral_state_[i].mit_int_tor; // 记录本帧积分力矩
    }
}

/**
 * @brief 应用重力补偿力矩或 MIT 积分力矩
 *
 * ARM_WITH_NUC 模式：
 *   - 若 NUC 发来的重力补偿 tau_g 在 50ms 内有效，
 *     以 tau_g + 积分力矩 作为目标力矩（前馈+积分补偿）；
 *   - 否则退化为仅使用 MIT 积分力矩。
 * 无 NUC 模式：始终使用 MIT 积分力矩。
 */
void ArmController::applyTauGOrMit()
{
#ifdef ARM_WITH_NUC
    float tau_g[7];
    if (tau_g_is_available() && tau_g_is_fresh(50)) {
        tau_g_get(tau_g);
        for (uint8_t i = 1; i <= 6; i++) {
            // 重力补偿前馈 + MIT 积分补偿
            arm_motor[i].setTargetTorque(tau_g[i] + mit_integral_state_[i].mit_int_tor);
            last_mit_int_tor_[i] = mit_integral_state_[i].mit_int_tor;
        }
        tau_g_clear_available(); // 消耗本帧数据
    } else {
        applyMitTorqueOnly(); // tau_g 超时，退化为 MIT 积分补偿
    }
#else
    applyMitTorqueOnly();
#endif
}

/**
 * @brief 向所有关节电机（[1]~[7]）发送控制指令
 *
 * @param interval 每条指令间的延时（ms
 *                 为防止 can 信箱溢出，interval 应大于 0 
 */
void ArmController::sendAllMotorCmd(uint32_t interval)
{
    for (uint8_t i = 1; i <= 7; i++) {
        // 关节 1-6 号电机可在 mit 和位置速度模式下切换，夹爪电机纯力控，使用 mit 模式
#ifdef MINER_ARM_1_TO_6_USE_POS_VEL
        if (i >= 1 && i <= 6) {
            arm_motor[i].controlPosVel();
        } else {
            arm_motor[i].controlMit();
        }
#else
        arm_motor[i].controlMit();
#endif
        osDelay(interval);
    }
}

/**
 * @brief 机械臂初始化
 *
 * 执行顺序：
 *  1. 清零状态变量及位姿数据；
 *  2. 设置各关节 MIT 控制增益（kp/kd）及积分参数（ki/limit）；
 *  3. 对所有电机连续发送两轮 MIT 模式切换指令（提高成功率）；
 *  4. 带重试机制逐个使能电机，最多重试 ARM_MOTOR_INIT_MAX_RETRY 次；
 *  5. 启动升降电机执行回零（触碰限位），并重置夹爪状态。
 */
void ArmController::init()
{
#ifdef ARM_WITH_NUC
    memset(&gripper_pos_, 0, sizeof(gripper_pos_)); // 清零末端位姿
#endif

    memset(deltaAngle_, 0, sizeof(deltaAngle_)); // 清零增量角
    reenable_count_ = 0;
    hinge_init_switch_ = 0;
    hinge_wait_ = 0;
    hinge_stop_count_ = 0;
    nuc_send_div_ = 0;

    // 步骤1：设置各关节目标值为0，并配置对应型号的 MIT 增益
    for (uint8_t i = 1; i <= 7; i++) {
        arm_motor[i].setTargetPosition(0.0f);
        arm_motor[i].setTargetVelocity(0.0f);
        arm_motor[i].setTargetTorque(0.0f);

        if (i == 1)
            arm_motor[i].setMitGains(DM10010_MOTOR_MIT_KP, DM10010_MOTOR_MIT_KD);
        else if (i == 2)
            arm_motor[i].setMitGains(DM8009_MOTOR_MIT_KP, DM8009_MOTOR_MIT_KD);
        else if (i == 7)
            arm_motor[i].setMitGains(0.0f, 0.0f); // 夹爪使用纯力矩控制，kp/kd 为0
        else
            arm_motor[i].setMitGains(DM4310_MOTOR_MIT_KP, DM4310_MOTOR_MIT_KD);

#ifdef MINER_ARM_1_TO_6_USE_POS_VEL
        if (i <= 6)
            arm_motor[i].setTargetVelocity(getJointPosVelLimit(i));
#endif
    }

    // 步骤2：初始化各关节 MIT 积分参数
    for (uint8_t i = 1; i <= 6; i++) {
        mit_integral_state_[i].mit_int = 0.0f;
        mit_integral_state_[i].mit_int_tor = 0.0f;
        last_mit_int_tor_[i] = 0.0f;

#ifdef MINER_ARM_1_TO_6_USE_POS_VEL
        mit_integral_state_[i].enabled = 0;
        mit_integral_state_[i].mit_ki = 0.0f;
        mit_integral_state_[i].mit_int_limit = 0.0f;
#else
        mit_integral_state_[i].enabled = 1;
        if (i == 1) {
            mit_integral_state_[i].mit_ki = DM10010_MOTOR_MIT_KI;
            mit_integral_state_[i].mit_int_limit = DM10010_MOTOR_MIT_INT_LIMIT;
        } else if (i == 2) {
            mit_integral_state_[i].mit_ki = DM8009_MOTOR_MIT_KI;
            mit_integral_state_[i].mit_int_limit = DM8009_MOTOR_MIT_INT_LIMIT;
        } else {
            mit_integral_state_[i].mit_ki = DM4310_MOTOR_MIT_KI;
            mit_integral_state_[i].mit_int_limit = DM4310_MOTOR_MIT_INT_LIMIT;
        }
#endif
    }

    // 步骤3：带重试的进行模式切换
    for (uint8_t i = 1; i <= 7; i++) {
        const DMControlMode target_mode = getJointControlMode(i);
        uint8_t mode_retry = 0;
        do { // 模式一致性校验：若反馈模式与目标模式不一致，则迭代“切模式+使能”最多5次
            arm_motor[i].switchControlMode(target_mode);
            osDelay(10);
            mode_retry++;
        } while (arm_motor[i].getControlMode() != target_mode && mode_retry < 5);
    }

    osDelay(200); // 等待所有电机完成模式切换（避免可能存在的边切模式边使能导致后续电机切换不成功

    // 步骤4：带重试地逐个使能电机，等待确认使能成功
    for (uint8_t i = 1; i <= 7; i++) {
        uint8_t retryCnt = 0;
        do {
            arm_motor[i].enable();
            osDelay(10);
            retryCnt++;
        } while (arm_motor[i].getErrorCode() != DMErr::DMErr_ENABLE && retryCnt < ARM_MOTOR_INIT_MAX_RETRY);
    }

    // 步骤5：启动升降电机回零，重置夹爪状态
    hinge_motor.setTargetVelocity(HINGE_ARM_SPD_MAX_RC); // 以最大速度驱动升降回零
    is_hinge_init_ = 0;
    gripper_cmd_ = GRIPPER_CMD_OPEN; // 初始指令：张开夹爪
    gripper_torque_target_ = 0.0f;
    gripper_torque_cmd_ = 0.0f;
    gripper_stall_cnt_ = 0;
    gripper_hold_ = 0;
    arm_motor[7].setTargetTorque(0.0f);
    sendAllMotorCmd(100); // 发送初始指令，帧间延时100ms防总线拥塞
}


/**
 * @brief 清除所有电机的错误码
 */
void ArmController::clearErr()
{
    for (uint8_t i = 1; i <= 7; i++) {
        DMErr currentErrCode = arm_motor[i].getErrorCode();
        if (currentErrCode != DMErr::DMErr_ENABLE && 
            currentErrCode != DMErr::DMErr_DISABLE) { // 当电机处于使能 / 失能之外的错误状态时才进行清除
            arm_motor[i].clearError();
            osDelay(1);
        }
    }
}

/**
 * @brief 周期性重使能关节电机
 *
 * 每 100 次调用执行一次，温度低于 80°C 时重新使能，
 * 防止因偶发错误（如欠压恢复）导致电机掉使能后无法自动恢复。
 */
void ArmController::reenableMotors()
{
    reenable_count_++;
    if (reenable_count_ % 100 == 0) {
        for (uint8_t i = 1; i <= 7; i++) {
            if (arm_motor[i].getTemperature() < 80) // 过热保护：超温不重使能
                arm_motor[i].enable();
                osDelay(1); // delay 防止 can 信箱溢出
        }
    }
}

/**
 * @brief 将各关节的待命增量角应用到目标位置（无NUC模式专用）
 *
 * 以当前关节实际位置为基准，加上 deltaAngle_ 增量，
 * 实现遥控器直接控制各关节运动。
 */
void ArmController::applyPendingJointDelta()
{
#ifndef ARM_WITH_NUC
    for (uint8_t i = 1; i <= 6; i++)
        setJointTarget(i, arm_motor[i].getPosition() + deltaAngle_[i]); // 当前位置+增量
#endif
}

/**
 * @brief 控制末端执行器在笛卡尔空间内平移
 *
 * ARM_WITH_NUC 模式：更新 wantedPos 的 xyz 坐标（含工作空间限位），
 *   并记录本帧增量，由 NUC 进行逆运动学解算。
 * 无 NUC 模式：将 dx/dy/dz 映射到关节1~3 的增量角，直接驱动关节。
 *
 * @param dx x 轴位移增量（m）
 * @param dy y 轴位移增量（m）
 * @param dz z 轴位移增量（m）
 */
void ArmController::applyDirectionControl(fp32 dx, fp32 dy, fp32 dz)
{
#ifdef ARM_WITH_NUC
    // 记录本帧平移增量（供 NUC 参考）
    gripper_pos_.deltaPos.x = dx;
    gripper_pos_.deltaPos.y = dy;
    gripper_pos_.deltaPos.z = dz;
    gripper_pos_.deltaPos.pitch = 0;
    gripper_pos_.deltaPos.yaw = 0;
    gripper_pos_.deltaPos.roll = 0;

    // 累积目标位置，并限制在工作空间范围内
    gripper_pos_.wantedPos.x = clampF32(gripper_pos_.wantedPos.x + dx, SUCTION_MIN_X, SUCTION_MAX_X);
    gripper_pos_.wantedPos.y = clampF32(gripper_pos_.wantedPos.y + dy, SUCTION_MIN_Y, SUCTION_MAX_Y);
    gripper_pos_.wantedPos.z = clampF32(gripper_pos_.wantedPos.z + dz, SUCTION_MIN_Z, SUCTION_MAX_Z);
#else
    // 无NUC：直接映射到关节1~3增量（注意关节2方向取反）
    deltaAngle_[1] = dx;
    deltaAngle_[2] = -dy;
    deltaAngle_[3] = dz;
    deltaAngle_[4] = 0.0f;
    deltaAngle_[5] = 0.0f;
    deltaAngle_[6] = 0.0f;
    applyPendingJointDelta();
#endif
}

/**
 * @brief 控制末端执行器姿态旋转
 *
 * ARM_WITH_NUC 模式：更新 wantedPos 的 pitch/yaw/roll（归一化到±π），
 *   由 NUC 进行逆运动学解算。
 * 无 NUC 模式：将 pitch/yaw/roll 映射到关节4~6 的增量角，直接驱动关节。
 *
 * @param yaw   偏航增量（rad）
 * @param pitch 俯仰增量（rad）
 * @param roll  横滚增量（rad）
 */
void ArmController::applyOrientationControl(fp32 yaw, fp32 pitch, fp32 roll)
{
#ifdef ARM_WITH_NUC
    // 记录本帧姿态增量
    gripper_pos_.deltaPos.pitch = pitch;
    gripper_pos_.deltaPos.yaw = yaw;
    gripper_pos_.deltaPos.roll = roll;
    gripper_pos_.deltaPos.x = 0;
    gripper_pos_.deltaPos.y = 0;
    gripper_pos_.deltaPos.z = 0;

    // 累积目标姿态，角度归一化到 (-π, π]
    gripper_pos_.wantedPos.pitch = wrapPi(gripper_pos_.wantedPos.pitch + pitch);
    gripper_pos_.wantedPos.yaw = wrapPi(gripper_pos_.wantedPos.yaw + yaw);
    gripper_pos_.wantedPos.roll = wrapPi(gripper_pos_.wantedPos.roll + roll);
#else
    // 无NUC：直接映射到关节4~6增量
    deltaAngle_[1] = 0.0f;
    deltaAngle_[2] = 0.0f;
    deltaAngle_[3] = 0.0f;
    deltaAngle_[4] = pitch;
    deltaAngle_[5] = yaw;
    deltaAngle_[6] = roll;
    applyPendingJointDelta();
#endif
}

/**
 * @brief 设置指定关节的目标角度（含限位保护）
 *
 * @param joint  关节编号（1~6）
 * @param target 目标角度（rad），自动限制在 [min, max] 范围内
 */
void ArmController::setJointTarget(uint8_t joint, fp32 target)
{
    if (joint < 1 || joint > 6)
        return;

    arm_motor[joint].setTargetPosition(clampF32(target, jointMinLimit(joint), jointMaxLimit(joint)));
}

/**
 * @brief 将各关节目标位置锁定为当前实际位置
 *
 * 用于通信中断、进入无力模式等情况，防止关节因目标偏差导致意外运动。
 */
void ArmController::holdJointTargets()
{
    for (uint8_t i = 1; i <= 6; i++)
        arm_motor[i].setTargetPosition(arm_motor[i].getPosition());
}

/** @brief 设置升降铰链电机目标速度（rad/s） */
void ArmController::setHingeTargetVelocity(fp32 vel)
{
    hinge_motor.setTargetVelocity(vel);
}

/** @brief 停止升降铰链电机 */
void ArmController::stopHinge()
{
    hinge_motor.setTargetVelocity(0.0f);
}

/**
 * @brief 进入无力/待机状态
 *
 * 锁定所有关节目标位置为当前位置，同步位姿状态，
 * 并停止升降电机，防止机械臂在失电或待机时产生意外运动。
 */
void ArmController::enterPowerless()
{
    holdJointTargets();                             // 关节锁定当前位置
    gripper_pos_.nowPos = gripper_pos_.wantedPos;   // 同步当前位姿
    stopHinge();                                    // 停止升降
}

/** @brief 返回升降铰链是否已完成回零初始化 */
bool ArmController::isHingeInitialized() const
{
    return is_hinge_init_ != 0;
}

/** @brief 返回指定关节的当前角度（rad），关节编号 1~6，越界返回 0 */
fp32 ArmController::getJointPosition(uint8_t joint) const
{
    if (joint < 1 || joint > 6)
        return 0.0f;
    return arm_motor[joint].getPosition();
}

/**
 * @brief 机械臂主控制周期函数（每个控制周期调用一次）
 *
 * 执行顺序：
 *  1. 更新夹爪力矩；
 *  2. 更新 MIT 积分补偿；
 *  3. （ARM_WITH_NUC）每5帧向NUC发送关节角度和末端位姿；
 *  4. 应用重力补偿或 MIT 积分力矩；
 *  5. （ARM_WITH_NUC 且非自定义控制器）应用NUC下发的关节角度指令；
 *  6. 发送所有电机控制指令；
 *  7. 执行升降电机控制；
 *  8. 若升降未完成初始化，持续检测初始化状态。
 */
void ArmController::controlStep()
{
    updateGripperTorque();  // 步骤1：夹爪力矩更新
#ifndef MINER_ARM_1_TO_6_USE_POS_VEL
    updateMitIntegral();    // 步骤2：MIT 积分计算
#endif

#ifdef ARM_WITH_NUC
    // 步骤3：5分频向NUC发送数据（降低总线占用
    if (++nuc_send_div_ >= 5) {
        nuc_send_div_ = 0;
        sendArmAnglesToNuc(); // 发送关节角度
        sendArmPoseToNuc();   // 发送末端目标位姿
    }

#ifndef MINER_ARM_1_TO_6_USE_POS_VEL
    applyTauGOrMit(); // 步骤4：应用重力补偿/MIT积分力矩
#endif
#ifndef USE_ARM_CUSTOM_CONTROLLER
    applyQCmdToTargets(); // 步骤5：应用NUC关节角度指令
#endif
#else
#ifndef MINER_ARM_1_TO_6_USE_POS_VEL
    applyMitTorqueOnly(); // 无NUC：仅使用 MIT 积分力矩
#endif
#endif

    sendAllMotorCmd(1);   // 步骤6：发送全部关节电机指令
    cmdHingeMotor();      // 步骤7：升降电机控制
    if (!is_hinge_init_)
        updateHingeInitState(); // 步骤8：升降未初始化则继续检测
}

/**
 * @brief CAN1 接收回调（机械臂模块暂不使用 CAN1 接收）
 */
void ArmController::onCan1Rx(const CanFrame& frame)
{
    (void)frame; // 未使用，避免编译警告
}

/**
 * @brief CAN2 接收回调，解析各电机反馈帧
 *
 * 依次尝试用收到的帧更新各关节电机和升降电机状态，
 * 若帧匹配成功则触发对应的在线检测钩子（detect_hook），
 * 用于掉线检测和超时报警。
 */
void ArmController::onCan2Rx(const CanFrame& frame)
{
    if (arm_motor[1].update(frame))
        detect_hook(ARM_M1_TOE);  // 关节1 在线
    if (arm_motor[2].update(frame))
        detect_hook(ARM_M2_TOE);  // 关节2 在线
    if (arm_motor[3].update(frame))
        detect_hook(ARM_M3_TOE);  // 关节3 在线
    if (arm_motor[4].update(frame))
        detect_hook(ARM_M4_TOE);  // 关节4 在线
    if (arm_motor[5].update(frame))
        detect_hook(ARM_M5_TOE);  // 关节5 在线
    if (arm_motor[6].update(frame))
        detect_hook(ARM_M6_TOE);  // 关节6 在线
    if (arm_motor[7].update(frame)) {
        // 夹爪电机：更新状态，暂不触发检测钩子
    }
    if (hinge_motor.update(frame))
        detect_hook(ARM_LIFTING_TOE); // 升降电机 在线
}

#endif
