#include "arm_task.h"
#include "tau_g.h"

#ifdef MINER_ARM

uint8_t err[7] = {0};  // 电机错误码

uint8_t enableArm_NOT_HAL_OK[7] = {2, 2, 2, 2, 2, 2, 2};
uint8_t can_cmd_HAL_OK[7] = {2, 2, 2, 2, 2, 2, 2};

// MIT积分控制状态
typedef struct {
    fp32 mit_int;           // 积分值
    fp32 mit_int_tor;       // 积分力矩输出
    fp32 mit_ki;            // 积分增益
    fp32 mit_int_limit;     // 积分限幅
    uint8_t enabled;        // 是否启用积分控制
} MitIntegralState;

// 每个电机的MIT积分状态（索引0未使用，1-6对应6个机械臂电机）
static MitIntegralState mit_integral_state[7] = {0};
// 记录上一周期已叠加到 target_torque 的积分扭矩，避免重复叠加
static fp32 last_mit_int_tor[7] = {0.0f};

// 夹爪控制状态
typedef enum {
    GRIPPER_CMD_NONE = 0,
    GRIPPER_CMD_OPEN,
    GRIPPER_CMD_CLOSE
} GripperCmd;

static GripperCmd gripper_cmd = GRIPPER_CMD_NONE;
static fp32 gripper_torque_target = 0.0f;
static fp32 gripper_torque_cmd = 0.0f;
static uint16_t gripper_stall_cnt = 0;
static uint8_t gripper_hold = 0;

// 吸盘位置
struct armPosition
{
    // Pose nowPos;
    // Pose wantedPos;
    // Pose deltaPos;
} suctionPos;

// 机械臂电机对象（非静态，供 service_can.cpp 中的 CAN 接收回调使用）
DMMotor arm_motor[8] = {
    DMMotor(0, 0, &hcan2, MotorType::DM10010),  // 无用对象，只是为了能按id索引对象
    // 机械臂1-6号电机
    DMMotor(CAN_ARM1_MST_ID, CAN_ARM1_SLV_ID, &hcan2, MotorType::DM10010),
    DMMotor(CAN_ARM2_MST_ID, CAN_ARM2_SLV_ID, &hcan2, MotorType::DM8009),
    DMMotor(CAN_ARM3_MST_ID, CAN_ARM3_SLV_ID, &hcan2, MotorType::DM4310),
    DMMotor(CAN_ARM4_MST_ID, CAN_ARM4_SLV_ID, &hcan2, MotorType::DM4310),
    DMMotor(CAN_ARM5_MST_ID, CAN_ARM5_SLV_ID, &hcan2, MotorType::DM4310),
    DMMotor(CAN_ARM6_MST_ID, CAN_ARM6_SLV_ID, &hcan2, MotorType::DM4310),
    // 夹爪电机
    DMMotor(CAN_ARM_GRIPPER_MST_ID, CAN_ARM_GRIPPER_SLV_ID, &hcan2, MotorType::DM4310),
};

// 机械臂铰链电机对象（非静态，供 service_can.cpp 中的 CAN 接收回调使用）
DJIMotor hinge_motor(CAN_ARM_LIFTING_ID - 0x200, &hcan2, MotorType::DJI_C620);
static Control::Pid speed_pid(Control::PidMode::Position, 20.0f, 10.0f, 0.05f, 10000.0f, 1000.0f);
static Control::DJISpeedCtrl speed_ctrl(&hinge_motor, speed_pid);
static uint8_t isHingeInit;  // 铰链电机是否完成初始化

// 控制量
static const uint8_t *robotMode;
static arm_mode armMode;

static uint8_t controller;  // 是1否0使用自定义控制器
// static uint8_t isPumpOn;   // 吸盘泵状态

uint8_t chassisOrArm;  // 用于键鼠信号的底盘与机械臂隔离，1表示键鼠控制机械臂
// uint8_t whetherKeyChange;//双板通讯的键鼠信号是否改变

// 双板通讯数据缓冲
static betweenTwoSTM_t board_tx_data;

fp32 deltaAngle[7] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};  // 暂存机械臂各电机角度变化量

// 控制指针
static const RC_ctrl_t *rc_p;  // 遥控器位置指针，需要初始化
// static const SerialArm_down_t *nuc_p_1;  // NUC数据位置。机械臂解算
// static const SerialArm_down_t *nuc_p_4;  // NUC数据位置。机械臂解算
// static SerialArm_down_t to_nuc_1;
// static SerialArm_down_t to_nuc_4;
static const remote_control_t *remoteControl_p;  // 图传链路控制
static const custom_robot_data_t *custom_robot_p;

typedef struct
{
    int8_t state;
    int8_t joint0_or_reserved;
    int16_t joint14;
    int16_t joint25;
    int16_t joint36;
} ArmJointAngleFrame;

static inline int16_t map_angle_to_i16(float rad)
{
    return (int16_t)CLIP_AND_MAP_TO_RANGE(rad, PI, INT16_MAX);
}

static void send_arm_angles_to_nuc(void)
{
    CanFrame frame;
    ArmJointAngleFrame payload;

    frame.id = CAN_ARM_TAUG_POS_ID;
    frame.len = 8;

    payload.state = 0;
    payload.joint0_or_reserved = 0;
    payload.joint14 = map_angle_to_i16(arm_motor[1].getPosition());
    payload.joint25 = map_angle_to_i16(arm_motor[2].getPosition());
    payload.joint36 = map_angle_to_i16(arm_motor[3].getPosition());
    memcpy(frame.data, &payload, sizeof(payload));
    CANx_SendData(&hcan1, frame);

    payload.state = 1;
    payload.joint0_or_reserved = 0;
    payload.joint14 = map_angle_to_i16(arm_motor[4].getPosition());
    payload.joint25 = map_angle_to_i16(arm_motor[5].getPosition());
    payload.joint36 = map_angle_to_i16(arm_motor[6].getPosition());
    memcpy(frame.data, &payload, sizeof(payload));
    CANx_SendData(&hcan1, frame);
}

/**
 * @brief  判断铰链电机要停止，用于铰链电机初始化
 * @note   通过检测电机速度在一段时间内是否持续为零来判断电机是否已到达物理限位
 *         一旦检测到停止，则将铰链状态设置为已初始化(`isInit = 1`)
 *         并将圈数(`revolutions`)清零，作为后续定位的参考零点
 * @param  None
 * @retval None
 */
static void whether_hinge_stop(void)
{
    static uint8_t isSwitch = 0, wait = 0, stop = 0;
    fp32 nowHingeSpeed = 0.0f;
    deadband_limit(hinge_motor.getVelocity(), nowHingeSpeed, HINGE_MOTOR_SPEED_DEADLINE);
    nowHingeSpeed = std::fabs(nowHingeSpeed);
    wait++;
    if (wait > 80) {  // 非阻塞式延时启动，防止上电瞬间误判
        if (isSwitch == 0 && nowHingeSpeed > HINGE_MOTOR_SPEED_DEADLINE)
            isSwitch = 1;
        else if (isSwitch == 1 && nowHingeSpeed == 0.0f) {
            isSwitch = 0;
            isHingeInit = 1;
            hinge_motor.setTargetVelocity(0.0f);
            // hingeCtrl.revolutions = 0;
            wait = 0;
        }
        if (nowHingeSpeed < HINGE_MOTOR_SPEED_DEADLINE)  // 连续停止检测，不关心电机是否运动过，用于若一开始就在限位附近
            stop++;
        else
            stop = 0;
        if (stop > 10) {
            isSwitch = 0;
            isHingeInit = 1;
            hinge_motor.setTargetVelocity(0.0f);
            // hingeCtrl.revolutions = 0;
            wait = 0;
        }
    }
}

/// @brief 铰链电机给定电压计算与发送
void cmd_hinge_motor(void)
{
    speed_ctrl.update();
    djiMotorControl(&hcan2, &hinge_motor);
}

/// @brief 夹爪打开
void gripper_open(void)
{
    gripper_cmd = GRIPPER_CMD_OPEN;
}

/// @brief 夹爪关闭
void gripper_close(void)
{
    gripper_cmd = GRIPPER_CMD_CLOSE;
    // 不在这里直接写目标力矩，交给更新函数做两段力矩切换
}

/// @brief 夹爪力矩更新（斜坡 + 到位保持
static void update_gripper_torque(void)
{
    if (gripper_cmd == GRIPPER_CMD_OPEN) {
        gripper_hold = 0;
        gripper_stall_cnt = 0;
        gripper_torque_target = GRIPPER_OPEN_TORQUE;
    } else if (gripper_cmd == GRIPPER_CMD_CLOSE) {
        if (!gripper_hold) {
            if (fabsf(arm_motor[7].getVelocity()) < GRIPPER_STALL_VEL_RAD_S)
                gripper_stall_cnt++;
            else
                gripper_stall_cnt = 0;

            if (gripper_stall_cnt >= GRIPPER_STALL_COUNT) {
                gripper_hold = 1;
            }
        }

        gripper_torque_target = gripper_hold ? -GRIPPER_CLOSE_TORQUE_HOLD : -GRIPPER_CLOSE_TORQUE_HIGH;
    }

    // 斜坡限制，防止力矩突变
    const fp32 max_step = GRIPPER_TORQUE_RAMP_RATE * ARM_TASK_CTRL_PERIOD_S;
    fp32 delta = gripper_torque_target - gripper_torque_cmd;
    if (delta > max_step)
        delta = max_step;
    else if (delta < -max_step)
        delta = -max_step;
    gripper_torque_cmd += delta;

    arm_motor[7].setTargetTorque(gripper_torque_cmd);
}

/// @brief 计算MIT积分前馈补偿力矩
static void update_mit_integral(void)
{
    const fp32 dt = ARM_TASK_CTRL_PERIOD_S;
    const fp32 deadband = ARM_MIT_INT_DEADBAND_RAD;
    const fp32 leak_rate = ARM_MIT_INT_LEAK_RATE;
    
    // 获取各电机的最大力矩限制
    static const fp32 TMAX[7] = {
        0.0f,
        DM10010_MOTOR_TMAX,  // 电机1
        DM8009_MOTOR_TMAX,   // 电机2
        DM4310_MOTOR_TMAX,   // 电机3
        DM4310_MOTOR_TMAX,   // 电机4
        DM4310_MOTOR_TMAX,   // 电机5
        DM4310_MOTOR_TMAX    // 电机6
    };
    
    for (uint8_t i = 1; i <= 6; i++)
    {
        mit_integral_state[i].mit_int_tor = 0.0f;

        // 检查积分控制是否启用，以及控制模式是否为MIT
        if (mit_integral_state[i].mit_ki <= 0.0f || !mit_integral_state[i].enabled ||
            arm_motor[i].getControlMode() != DMControlMode::DMControlMode_MIT)
        {
            mit_integral_state[i].mit_int = 0.0f;
            last_mit_int_tor[i] = 0.0f;
            continue;
        }

        // 计算位置误差
        fp32 error = arm_motor[i].getTargetPosition() - arm_motor[i].getPosition();

        fp32 decay = 1.0f;
        if (leak_rate > 0.0f)
        {
            decay = 1.0f - leak_rate * dt;
            if (decay < 0.0f)
                decay = 0.0f;
        }

        // 死区：误差很小不积分，避免抖动导致积分乱飘
        if (deadband > 0.0f && fabsf(error) < deadband)
        {
            if (leak_rate > 0.0f)
                mit_integral_state[i].mit_int *= decay;
        }
        else
        {
            // 抗饱和：若总力矩已饱和且误差会继续把输出推向饱和方向，则暂停积分（可选泄放）
            fp32 torque_i = mit_integral_state[i].mit_int * mit_integral_state[i].mit_ki;
            fp32 torque_total = arm_motor[i].getTargetTorque() + torque_i;
            uint8_t saturated = (fabsf(torque_total) >= TMAX[i]);
            if (!saturated || (error * torque_total) <= 0.0f)
            {
                mit_integral_state[i].mit_int += error * dt;
            }
            else if (leak_rate > 0.0f)
            {
                mit_integral_state[i].mit_int *= decay;
            }
        }

        // 积分输出限幅（并考虑前馈力矩占用的余量，保证总输出不会因为积分项而撞TMAX）
        fp32 torque_limit = (mit_integral_state[i].mit_int_limit > 0.0f) ? mit_integral_state[i].mit_int_limit : TMAX[i];
        if (torque_limit > TMAX[i])
            torque_limit = TMAX[i];
        fp32 headroom = TMAX[i] - fabsf(arm_motor[i].getTargetTorque());
        if (headroom < 0.0f)
            headroom = 0.0f;
        if (torque_limit > headroom)
            torque_limit = headroom;
        if (torque_limit <= 0.0f)
        {
            mit_integral_state[i].mit_int = 0.0f;
            continue;
        }

        fp32 max_int = torque_limit / mit_integral_state[i].mit_ki;
        limit_angle(mit_integral_state[i].mit_int, mit_integral_state[i].mit_int, -max_int, max_int);
        mit_integral_state[i].mit_int_tor = mit_integral_state[i].mit_int * mit_integral_state[i].mit_ki;
    }
}

/// @brief  发送所有机械臂电机控制命令
/// @param interval can发送间隔
static void CAN_cmd_arm_all(uint32_t interval)
{
    for (uint8_t i = 1; i <= 7; i++) {
        arm_motor[i].controlMit();
        osDelay(interval);
    }
}

/// @brief  发送双板通讯数据
static void CAN_board_send(void)
{
    // 准备双板通讯数据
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

    // 发送双板通讯数据（一次调用发送3帧）
    send_board_comm_data(&board_tx_data);
}

/**
 * @brief  初始化机械臂控制参数
 * @note   为所有臂电机和铰链电机设置初始状态
 *         - 将机械臂模式设置为方向控制
 *         - 启用自定义控制器
 *         - 初始化6个DM系列臂电机角度并使能
 *         - 初始化铰链电机的PID控制器并设置初始速度
 *         - 气泵关闭
 *         - 向电机发送初始CAN命令
 * @param  None
 * @retval None
 */
static void init_arm_ctrls(void)
{
    armMode = DIRECTION;
    controller = 1;  // 启用自定义控制器
    // isPumpOn = 0;
    chassisOrArm = 1;  // 初始化为机械臂
    // whetherKeyChange = 0;

    // 初始化双板通讯链路
    init_arm_board_link();

    // 机械臂控制参量初始化
    for (uint8_t i = 1; i <= 7; i++) {
        arm_motor[i].setTargetPosition(0.0f);
        arm_motor[i].setTargetVelocity(0.0f);
        arm_motor[i].setTargetTorque(0.0f);

        if (i == 1)
            arm_motor[i].setMitGains(DM10010_MOTOR_MIT_KP, DM10010_MOTOR_MIT_KD);
        else if (i == 2)
            arm_motor[i].setMitGains(DM8009_MOTOR_MIT_KP, DM8009_MOTOR_MIT_KD);
        else if (i == 7)
            arm_motor[i].setMitGains(0.0f, 0.0f);  // 夹爪纯力控
        else
            arm_motor[i].setMitGains(DM4310_MOTOR_MIT_KP, DM4310_MOTOR_MIT_KD);
    }
    
    // 初始化MIT积分控制状态
    for (uint8_t i = 1; i <= 6; i++) {
        mit_integral_state[i].mit_int = 0.0f;
        mit_integral_state[i].mit_int_tor = 0.0f;
        mit_integral_state[i].enabled = 1;  // 默认启用
        last_mit_int_tor[i] = 0.0f;
        
        if (i == 1) {
            mit_integral_state[i].mit_ki = DM10010_MOTOR_MIT_KI;
            mit_integral_state[i].mit_int_limit = DM10010_MOTOR_MIT_INT_LIMIT;
        } else if (i == 2) {
            mit_integral_state[i].mit_ki = DM8009_MOTOR_MIT_KI;
            mit_integral_state[i].mit_int_limit = DM8009_MOTOR_MIT_INT_LIMIT;
        } else {
            mit_integral_state[i].mit_ki = DM4310_MOTOR_MIT_KI;
            mit_integral_state[i].mit_int_limit = DM4310_MOTOR_MIT_INT_LIMIT;
        }
    }

    // 向电机写入寄存器参数，设置模式
    for (uint8_t j = 0; j < 2; j++)
        for (uint8_t i = 1; i <= 7; i++) {
            arm_motor[i].switchControlMode(DMControlMode::DMControlMode_MIT);
            osDelay(10);
        }

    // 机械臂电机使能初始化
    for (uint8_t i = 1; i <= 7; i++) {
        uint8_t retryCnt = 0;
        do {
            arm_motor[i].enable();
            osDelay(10);  // 等待电机响应

            retryCnt++;

        } while (arm_motor[i].getErrorCode() != DMErr::DMErr_ENABLE && retryCnt < ARM_MOTOR_INIT_MAX_RETRY);
    }

    // suctionPos.wantedPos = suctionPos.nowPos;            // 防止上电突然移动
    hinge_motor.setTargetVelocity(HINGE_ARM_SPD_MAX_RC);  // 铰链电机初始速度
    isHingeInit = 0;
    // 夹爪初始状态
    gripper_cmd = GRIPPER_CMD_NONE;
    gripper_torque_target = 0.0f;
    gripper_torque_cmd = 0.0f;
    gripper_stall_cnt = 0;
    gripper_hold = 0;
    arm_motor[7].setTargetTorque(0.0f);
    CAN_cmd_arm_all(100);
}

/// @brief 机械臂电机重新使能
void motor_reenable(void)
{
    static uint8_t count = 0;
    count++;
    if (count % 100 == 0)  // 每100次调用使能一次电机
        for (uint8_t i = 1; i <= 6; i++) {
            if (arm_motor[i].getTemperature() < 80)  // 电机温度正常
                arm_motor[i].enable();
        }
}

// void cmd_to_nuc_DMangle(struct armMotorCtrl_t motor[])
// {
//     SerialArm_down_formated_t data1;
//     to_nuc_1.joint14 = motor[1].angle;
//     to_nuc_1.joint25 = motor[2].angle;
//     to_nuc_1.joint36 = motor[3].angle;
//     SerialArm_down_encode(to_nuc_1, data1);
//     SerialArm_down_formated_t data2;
//     to_nuc_4.joint14 = motor[4].angle;
//     to_nuc_4.joint25 = motor[5].angle;
//     to_nuc_4.joint36 = motor[6].angle;
//     SerialArm_down_encode(to_nuc_4, data2);
//     CAN_cmd_serialArmUp_1(&data1);
//     CAN_cmd_serialArmUp_2(&data2);
// }

// void calc_motor_angle(struct armMotorCtrl_t motor[], Pose deltaPos)
// {
//     SerialArm_up_formated_t data;
//     SerialArm_up_encode(deltaPos, &data);
//     CAN_cmd_serialArmUp(&data);
//     motor[1].wantedAngle = nuc_p_1->joint14;
//     motor[2].wantedAngle = nuc_p_1->joint25;
//     motor[3].wantedAngle = nuc_p_1->joint36;
//     motor[4].wantedAngle = nuc_p_4->joint14;
//     motor[5].wantedAngle = nuc_p_4->joint25;
//     motor[6].wantedAngle = nuc_p_4->joint36;
//     limit_angle(armCtrl[1].wantedAngle, armCtrl[1].wantedAngle, MOTOR_1_MIN_LIMIT_ANGLE, MOTOR_1_MAX_LIMIT_ANGLE);
//     limit_angle(armCtrl[2].wantedAngle, armCtrl[2].wantedAngle, MOTOR_2_MIN_LIMIT_ANGLE, MOTOR_2_MAX_LIMIT_ANGLE);
//     limit_angle(armCtrl[3].wantedAngle, armCtrl[3].wantedAngle, MOTOR_3_MIN_LIMIT_ANGLE, MOTOR_3_MAX_LIMIT_ANGLE);
//     limit_angle(armCtrl[4].wantedAngle, armCtrl[4].wantedAngle, MOTOR_4_MIN_LIMIT_ANGLE, MOTOR_4_MAX_LIMIT_ANGLE);
//     limit_angle(armCtrl[5].wantedAngle, armCtrl[5].wantedAngle, MOTOR_5_MIN_LIMIT_ANGLE, MOTOR_5_MAX_LIMIT_ANGLE);
//     limit_angle(armCtrl[6].wantedAngle, armCtrl[6].wantedAngle, MOTOR_6_MIN_LIMIT_ANGLE, MOTOR_6_MAX_LIMIT_ANGLE);
// }

// 方位控制
void get_direction_control(fp32 dx_axis, fp32 dy_axis, fp32 dz_axis)
{
    // 限位
    // if (suctionPos.wantedPos.z >= SUCTION_MAX_Z && dz_axis > 0) {
    // }
    // else if (suctionPos.wantedPos.z <= SUCTION_MIN_Z && dz_axis < 0) {
    // }
#    ifdef ARM_WITH_NUC
    suctionPos.deltaPos.x = dx_axis;
    suctionPos.deltaPos.y = dy_axis;
    suctionPos.deltaPos.z = dz_axis;
    suctionPos.deltaPos.pitch = 0;
    suctionPos.deltaPos.yaw = 0;
    suctionPos.deltaPos.roll = 0;
#    else
    deltaAngle[1] = dx_axis;
    deltaAngle[2] = -dy_axis;
    deltaAngle[3] = dz_axis;
    deltaAngle[4] = 0;
    deltaAngle[5] = 0;
    deltaAngle[6] = 0;
#    endif
}

// 朝向控制
void get_orientation_control(fp32 yaw, fp32 pit, fp32 roll)
{
#    ifdef ARM_WITH_NUC
    suctionPos.deltaPos.pitch = pit;
    suctionPos.deltaPos.yaw = yaw;
    suctionPos.deltaPos.roll = roll;
    suctionPos.deltaPos.x = 0;
    suctionPos.deltaPos.y = 0;
    suctionPos.deltaPos.z = 0;
#    else
    deltaAngle[1] = 0;
    deltaAngle[2] = 0;
    deltaAngle[3] = 0;
    deltaAngle[4] = pit;
    deltaAngle[5] = yaw;
    deltaAngle[6] = roll;
#    endif
}

void get_storage(void)
{
    //     static uint8_t init = 0, align = 0, goal = 0, wait = 0;
    //     static fp32 set_store_angle[2][6] = {{0.1, -1.68, 1.265, -0.316, -0.116, 0.043}, {0.138, -0.256, 2.65, 1.29,
    //     -0.18, -0.076}}; // 设定角度待调试 static int16_t hingeSetPos[2] = {11, 12}; armMode = STORE_TEM;
    //     // 初始化抬升
    //     if (!init)
    //     {
    //         hingeCtrl.wantedSpeed = HINGE_ARM_SPD_MAX_RC;
    // #ifndef ARM_WITH_NUC
    //         armCtrl[1].delta_angle = -armCtrl[1].angle;
    //         armCtrl[2].delta_angle = -armCtrl[2].angle;
    //         armCtrl[3].delta_angle = -armCtrl[3].angle;
    // #else
    //         armCtrl[1].wantedAngle = 0;
    //         armCtrl[2].wantedAngle = 0;
    //         armCtrl[3].wantedAngle = 0;
    // #endif
    //         hingeCtrl.isInit = 0;
    //         init = 1;
    //     }
    //     if (!goal && hingeCtrl.isInit)
    //     {
    //         goal = 1;
    //         for (uint8_t i = 1; i <= 6; i++)
    //         {
    //             armCtrl[i].delta_angle = set_store_angle[rc_p->rc.ch[SWITCH_SD] - 1][i - 1] - armCtrl[i].angle;
    //             armCtrl[i].wantedAngle = set_store_angle[rc_p->rc.ch[SWITCH_SD] - 1][i - 1];
    //             goal &= (fabs(armCtrl[i].delta_angle) < 0.001);
    //         }
    //         goal &= hingeCtrl.isInit;
    //     }
    //     else if (goal)
    //     {
    //         if (abs(hingeSetPos[rc_p->rc.ch[SWITCH_SD] - 1] - hingeCtrl.revolutions) < 1)
    //         {
    //             hingeCtrl.wantedSpeed = 0;
    //             align = 1;
    //         }
    //         else
    //         {
    //             align = 0;
    //             hingeCtrl.wantedSpeed = (hingeSetPos[rc_p->rc.ch[SWITCH_SD] - 1] - hingeCtrl.revolutions) > 0 ?
    //             -HINGE_ARM_SPD_MAX_RC : HINGE_ARM_SPD_MAX_RC;
    //         }
    //         if (align)
    //         {
    //             if (switch_is_mid(rc_p->rc.ch[AIR_PUMP]))
    //             {
    //                 laser_off();
    //                 isPumpOn = 0;
    //             }
    //             else if (switch_is_down(rc_p->rc.ch[AIR_PUMP]))
    //             {
    //                 laser_on();
    //                 isPumpOn = 1;
    // #ifndef ARM_WITH_NUC
    //                 armCtrl[2].delta_angle = -0.01;
    // #else
    //                 armCtrl[2].wantedAngle = armCtrl[2].angle - 0.01;
    // #endif
    //             }
    //             wait++;
    //             // 放完后回正
    //             if (wait > 200)
    //             {
    //                 for (uint8_t i = 1; i <= 6; i++)
    //                     armCtrl[i].wantedAngle = 0;
    //                 hingeCtrl.wantedSpeed = HINGE_ARM_SPD_MAX_RC;
    //                 hingeCtrl.isInit = 0;
    //                 armMode = STORE;
    //                 init = 0;
    //                 align = 0;
    //                 goal = 0;
    //                 wait = 0;
    //             }
    //         }
    //     }
}

/// @brief 键鼠自动放矿，测试用
/// @param
void get_storage_keyboard(uint8_t minePOS, uint8_t mineMODE)
{
    //     static uint8_t init = 0, align = 0, goal = 0, wait = 0;
    //     static fp32 set_store_angle[2][6] = {{0.1, -1.68, 1.265, -0.316, -0.116, 0.043}, {0.138, -0.256, 2.65, 1.29,
    //     -0.18, -0.076}}; // 设定角度待调试 static int16_t hingeSetPos[2] = {11, 12};
    //     // 初始化抬升
    //     if (!init)
    //     {
    //         hingeCtrl.wantedSpeed = HINGE_ARM_SPD_MAX_RC;
    // #ifndef ARM_WITH_NUC
    //         armCtrl[1].delta_angle = -armCtrl[1].angle;
    //         armCtrl[2].delta_angle = -armCtrl[2].angle;
    //         armCtrl[3].delta_angle = -armCtrl[3].angle;
    // #else
    //         armCtrl[1].wantedAngle = 0;
    //         armCtrl[2].wantedAngle = 0;
    //         armCtrl[3].wantedAngle = 0;
    // #endif
    //         hingeCtrl.isInit = 0;
    //         init = 1;
    //     }
    //     if (!goal && hingeCtrl.isInit)
    //     {
    //         goal = 1;
    //         for (uint8_t i = 1; i <= 6; i++)
    //         {
    //             armCtrl[i].delta_angle = set_store_angle[minePOS][i - 1] - armCtrl[i].angle;
    //             armCtrl[i].wantedAngle = set_store_angle[minePOS][i - 1];
    //             goal &= (fabs(armCtrl[i].delta_angle) < 0.001);
    //         }
    //         goal &= hingeCtrl.isInit;
    //     }
    //     else if (goal)
    //     {
    //         if (abs(hingeSetPos[minePOS] - hingeCtrl.revolutions) < 1)
    //         {
    //             hingeCtrl.wantedSpeed = 0;
    //             align = 1;
    //         }
    //         else
    //         {
    //             align = 0;
    //             hingeCtrl.wantedSpeed = (hingeSetPos[minePOS] - hingeCtrl.revolutions) > 0 ? -HINGE_ARM_SPD_MAX_RC :
    //             HINGE_ARM_SPD_MAX_RC;
    //         }
    //         if (align)
    //         {
    //             if (mineMODE)
    //             {
    //                 laser_off();
    //                 isPumpOn = 0;
    //             }
    //             else
    //             {
    //                 laser_on();
    //                 isPumpOn = 1;
    // #ifndef ARM_WITH_NUC
    //                 armCtrl[2].delta_angle = -0.01;
    // #else
    //                 armCtrl[2].wantedAngle = armCtrl[2].angle - 0.01;
    // #endif
    //             }
    //             wait++;
    //             // 放完后回正
    //             if (wait > 200)
    //             {
    //                 for (uint8_t i = 1; i <= 6; i++)
    //                     armCtrl[i].wantedAngle = 0;
    //                 hingeCtrl.wantedSpeed = HINGE_ARM_SPD_MAX_RC;
    //                 hingeCtrl.isInit = 0;
    //                 armMode = STORE;
    //                 init = 0;
    //                 align = 0;
    //                 goal = 0;
    //                 wait = 0;
    //             }
    //         }
    //     }
}

/// @brief 获取机械臂控制信号
void get_arm_control_sig(void)
{
    static int16_t left_LR_channel = 0, left_BF_channel = 0, right_BF_channel = 0, right_LR_channel = 0;
    static uint16_t shiftPressTime = 0;
    static uint16_t WPressTime = 0;
    static uint8_t pumpPress = 0;
    static uint8_t lastPumpMode = 0;
    static uint8_t minePOS = 3;             // 初始化为无效值
    static uint8_t mineMODE = 3;            // 初始化为无效值
    static bool armCtrlKeyDir[6] = {0};  // 用于键鼠的方向模式控制
    static bool armCtrlKeyOri[6] = {0};  // 用于键鼠的朝向模式控制
    static bool hingeCtrlKey[2] = {0};   // 用于键鼠的机械臂铰链控制
    if (*robotMode == ROBOT_STATE_POWERLESS || controller != 1) {
        for (uint8_t i = 1; i <= 6; i++) {
            arm_motor[i].setTargetPosition(arm_motor[i].getPosition());
            // armCtrl[i].wantedAngle = armCtrl[i].angle;
            // armCtrl[i].zeroVoltMark = 1;
        }
        // suctionPos.wantedPos = suctionPos.nowPos;
        // hingeCtrl.zeroCurrentMark = 1;
        // isPumpOn = 0;
    }
    if (key_has_changed()) {
        // 模式选择，键鼠控制时需首先选择
        if (remoteControl_p->keyboard_value & MINER_ARM_DIR_MODE) {
            armMode = DIRECTION;
            chassisOrArm = 1;
        }
        if (remoteControl_p->keyboard_value & MINER_ARM_ORI_MODE) {
            armMode = ORIENTATION;
            chassisOrArm = 1;
        }
        /*if (remoteControl_p->keyboard_value & MINER_ARM_HINGE_MODE) {
            armMode = HINGE;
            chassisOrArm = 1;
            hingeCtrl.zeroCurrentMark = 0;
        }*/
        if (armMode != STORE && remoteControl_p->keyboard_value & MINER_ARM_STO_MODE) {
            armMode = STORE_TEM;
            chassisOrArm = 1;
            mineMODE = 1;
        }
        if (armMode != STORE && remoteControl_p->keyboard_value & MINER_ARM_FET_MODE) {
            armMode = STORE_TEM;
            chassisOrArm = 1;
            mineMODE = 0;
        }
        if (remoteControl_p->keyboard_value & CHASSIS_OR_ARM) {
            armMode = ARM_NULL;
            chassisOrArm = 0;
        }
        if (armMode == STORE_TEM) {
            if (remoteControl_p->keyboard_value & MINER_STO_MODE_1) minePOS = 0;
            if (remoteControl_p->keyboard_value & MINER_STO_MODE_2) minePOS = 1;
        }
        // if (remoteControl_p->keyboard_value & MINER_ARM_LASER)
        // {
        //     if (shiftPressTime < PRESS_LONG_TIME)
        //     {
        //         shiftPressTime += LASER_CTRL_TIME;
        //         pumpPress = 0;
        //     }
        //     else // 已经按了足够长的时间了，可以不用再增加了，
        //     {
        //         if (!pumpPress)
        //         {
        //             if (isPumpOn)
        //             {
        //                 isPumpOn = 0;
        //             }
        //             else
        //             {
        //                 isPumpOn = 1;
        //             }
        //         }
        //         pumpPress = 1;
        //     }
        // }
        // else
        //     shiftPressTime = 0;
        // if (armMode != FETCH && remoteControl_p->keyboard_value & MINER_ARM_FET_MODE) {
        //     armMode = FETCH;
        //     for (uint8_t i = 1; i <= 6; i++)
        //         armCtrl[i].zeroVoltMark = 0;
        // }

        if (armMode == DIRECTION) {
            armCtrlKeyDir[0] = remoteControl_p->keyboard_value & MINER_ARM_X_FORTH != 0;
            armCtrlKeyDir[1] = remoteControl_p->keyboard_value & MINER_ARM_X_BACK != 0;
            armCtrlKeyDir[2] = remoteControl_p->keyboard_value & MINER_ARM_Y_LEFT != 0;
            armCtrlKeyDir[3] = remoteControl_p->keyboard_value & MINER_ARM_Y_RIGHT != 0;
            armCtrlKeyDir[4] = remoteControl_p->keyboard_value & MINER_ARM_Z_UP != 0;
            armCtrlKeyDir[5] = remoteControl_p->keyboard_value & MINER_ARM_Z_DOWN != 0;
            get_direction_control((armCtrlKeyDir[0] - armCtrlKeyDir[1]) * TRANSLATION_DELTA_MAX_KEY,
                                  (armCtrlKeyDir[2] - armCtrlKeyDir[3]) * TRANSLATION_DELTA_MAX_KEY,
                                  (armCtrlKeyDir[4] - armCtrlKeyDir[5]) * TRANSLATION_DELTA_MAX_KEY);
        }
        if (armMode == ORIENTATION) {
            armCtrlKeyOri[0] = remoteControl_p->keyboard_value & MINER_ARM_PITCH_UP != 0;
            armCtrlKeyOri[1] = remoteControl_p->keyboard_value & MINER_ARM_PITCH_DOWN != 0;
            armCtrlKeyOri[2] = remoteControl_p->keyboard_value & MINER_ARM_YAW_LEFT != 0;
            armCtrlKeyOri[3] = remoteControl_p->keyboard_value & MINER_ARM_YAW_RIGHT != 0;
            armCtrlKeyOri[4] = remoteControl_p->keyboard_value & MINER_ARM_ROLL_POS != 0;
            armCtrlKeyOri[5] = remoteControl_p->keyboard_value & MINER_ARM_ROLL_NEG != 0;
            get_orientation_control((armCtrlKeyOri[0] - armCtrlKeyOri[1]) * ORIENTATION_DELTA_MAX_KEY,
                                    (armCtrlKeyOri[2] - armCtrlKeyOri[3]) * ORIENTATION_DELTA_MAX_KEY,
                                    (armCtrlKeyOri[4] - armCtrlKeyOri[5]) * ORIENTATION_DELTA_MAX_KEY);
        }
        if (chassisOrArm && isHingeInit) {
            hingeCtrlKey[0] = remoteControl_p->keyboard_value & HINGE_UP != 0;
            hingeCtrlKey[1] = remoteControl_p->keyboard_value & HINGE_DOWN != 0;
            // if (hingeCtrlKey[0] - hingeCtrlKey[1])
            //     hingeCtrl.zeroCurrentMark = 0;
            hinge_motor.setTargetVelocity((hingeCtrlKey[0] - hingeCtrlKey[1]) * HINGE_ARM_DELTA_MAX_KEY);
            // hingeCtrl.wantedSpeed = (hingeCtrlKey[0] - hingeCtrlKey[1]) * HINGE_ARM_DELTA_MAX_KEY;
        }
        if (armMode == STORE_TEM) {
            if (minePOS == 3 || mineMODE == 3) {
                // 不做动作
            }
            else {
                get_storage_keyboard(minePOS, mineMODE);
            }
        }
        if (armMode == STORE) {
            minePOS = 3;
            mineMODE = 3;
        }
        // if(armMode == FETCH){
        //     get_fetch();
        // }
#    ifndef ARM_WITH_NUC
        if (armMode != STORE && armMode != FETCH) {
            float TempArmPos[7];
            limit_angle(arm_motor[1].getPosition() + deltaAngle[1],
                        TempArmPos[1],
                        MOTOR_1_MIN_LIMIT_ANGLE,
                        MOTOR_1_MAX_LIMIT_ANGLE);
            limit_angle(arm_motor[2].getPosition() + deltaAngle[2],
                        TempArmPos[2],
                        MOTOR_2_MIN_LIMIT_ANGLE,
                        MOTOR_2_MAX_LIMIT_ANGLE);
            limit_angle(arm_motor[3].getPosition() + deltaAngle[3],
                        TempArmPos[3],
                        MOTOR_3_MIN_LIMIT_ANGLE,
                        MOTOR_3_MAX_LIMIT_ANGLE);
            limit_angle(arm_motor[4].getPosition() + deltaAngle[4],
                        TempArmPos[4],
                        MOTOR_4_MIN_LIMIT_ANGLE,
                        MOTOR_4_MAX_LIMIT_ANGLE);
            limit_angle(arm_motor[5].getPosition() + deltaAngle[5],
                        TempArmPos[5],
                        MOTOR_5_MIN_LIMIT_ANGLE,
                        MOTOR_5_MAX_LIMIT_ANGLE);
            limit_angle(arm_motor[6].getPosition() + deltaAngle[6],
                        TempArmPos[6],
                        MOTOR_6_MIN_LIMIT_ANGLE,
                        MOTOR_6_MAX_LIMIT_ANGLE);
            for (uint8_t i = 1; i <= 6; i++) arm_motor[i].setTargetPosition(TempArmPos[i]);
            // armCtrl[i].wantedAngle = armCtrl[i].angle + armCtrl[i].delta_angle;
            // armCtrl[i].wantedAngle = kalmanFilter(&kfpArmWantAgl[i], armCtrl[i].wantedAngle);
        }
#    endif
    }
    else {
        if (switch_is_down(rc_p->rc.ch[RC_CHASSIS_OR_ARM])) {
            rc_deadband_limit(rc_p->rc.ch[HANDLE_LEFT_LR], left_LR_channel, GIMBAL_RC_DEADLINE);
            rc_deadband_limit(rc_p->rc.ch[HANDLE_LEFT_BF], left_BF_channel, GIMBAL_RC_DEADLINE);
            rc_deadband_limit(rc_p->rc.ch[HANDLE_RIGHT_BF], right_BF_channel, GIMBAL_RC_DEADLINE);
            rc_deadband_limit(rc_p->rc.ch[HANDLE_RIGHT_LR], right_LR_channel, GIMBAL_RC_DEADLINE);
            // for (uint8_t i = 1; i <= 6; i++)
            //     armCtrl[i].zeroVoltMark = 0;
            if (switch_is_up(rc_p->rc.ch[RC_ARM_MODE])) {
                armMode = DIRECTION;
                get_direction_control(left_BF_channel * TRANSLATION_RC_SEN,
                                      left_LR_channel * TRANSLATION_RC_SEN,
                                      right_BF_channel * TRANSLATION_RC_SEN);
            }
            else if (switch_is_mid(rc_p->rc.ch[RC_ARM_MODE])) {
                armMode = ORIENTATION;
                get_orientation_control(left_LR_channel * ORIENTATION_RC_SEN,
                                        left_BF_channel * ORIENTATION_RC_SEN,
                                        right_LR_channel * ORIENTATION_RC_SEN);
                if (isHingeInit) {
                    hinge_motor.setTargetVelocity(-right_BF_channel * HINGE_ARM_RC_SEN);
                }
            }
            else if (switch_is_down(rc_p->rc.ch[RC_ARM_MODE])) {
                if (armMode != STORE) get_storage();
            }
#    ifndef ARM_WITH_NUC
            if (armMode != STORE && armMode != FETCH) {
                float TempArmPos[7];
                limit_angle(arm_motor[1].getPosition() + deltaAngle[1],
                            TempArmPos[1],
                            MOTOR_1_MIN_LIMIT_ANGLE,
                            MOTOR_1_MAX_LIMIT_ANGLE);
                limit_angle(arm_motor[2].getPosition() + deltaAngle[2],
                            TempArmPos[2],
                            MOTOR_2_MIN_LIMIT_ANGLE,
                            MOTOR_2_MAX_LIMIT_ANGLE);
                limit_angle(arm_motor[3].getPosition() + deltaAngle[3],
                            TempArmPos[3],
                            MOTOR_3_MIN_LIMIT_ANGLE,
                            MOTOR_3_MAX_LIMIT_ANGLE);
                limit_angle(arm_motor[4].getPosition() + deltaAngle[4],
                            TempArmPos[4],
                            MOTOR_4_MIN_LIMIT_ANGLE,
                            MOTOR_4_MAX_LIMIT_ANGLE);
                limit_angle(arm_motor[5].getPosition() + deltaAngle[5],
                            TempArmPos[5],
                            MOTOR_5_MIN_LIMIT_ANGLE,
                            MOTOR_5_MAX_LIMIT_ANGLE);
                limit_angle(arm_motor[6].getPosition() + deltaAngle[6],
                            TempArmPos[6],
                            MOTOR_6_MIN_LIMIT_ANGLE,
                            MOTOR_6_MAX_LIMIT_ANGLE);

                for (uint8_t i = 1; i <= 6; i++) arm_motor[i].setTargetPosition(TempArmPos[i]);
                // armCtrl[i].wantedAngle = armCtrl[i].angle + armCtrl[i].delta_angle;
                // armCtrl[i].wantedAngle = kalmanFilter(&kfpArmWantAgl[i], armCtrl[i].wantedAngle);
            }
#    endif
        }
        else if ((switch_is_up(rc_p->rc.ch[RC_CHASSIS_OR_ARM])) && (switch_is_down(rc_p->rc.ch[RC_ARM_MODE])) &&
                 isHingeInit) {
            rc_deadband_limit(rc_p->rc.ch[HANDLE_RIGHT_BF], right_BF_channel, GIMBAL_RC_DEADLINE);
            hinge_motor.setTargetVelocity(-right_BF_channel * HINGE_ARM_RC_SEN);
            // hingeCtrl.wantedSpeed = -right_BF_channel * HINGE_ARM_RC_SEN;
        }
        if (*robotMode != ROBOT_STATE_POWERLESS) {
            if (switch_is_up(rc_p->rc.ch[RC_GRIPPER]) ) {
                gripper_open();
            }
            else if (switch_is_down(rc_p->rc.ch[RC_GRIPPER]) ) {
                gripper_close();
            }
        }
}

// 末端关节旋转测试
// void cal_suction_pos(struct armMotorCtrl_t armctrl[])
// {
//     float q[7] = {0, 0, 0, 0, 0, 0, 0};
//     q[0] = 0;
//     q[1] = arm_motor[1].getAngleRad();
//     q[2] = arm_motor[2].getAngleRad();
//     q[3] = arm_motor[3].getAngleRad();
//     q[4] = arm_motor[4].getAngleRad();
//     q[5] = arm_motor[5].getAngleRad();
//     q[6] = arm_motor[6].getAngleRad();
//     // Pose pose = fkine(q);
//     suctionPos.nowPos = fkine(q);
//     // print_pose("Wrist Rotation (90 deg)", pose);
// }

// Pose fkine(float value[7])
// {
//     // 关节参数计算
//     Matrix4x4 T[7];

//     // 关节0: Prismatic (d = value[0])
//     T[0] = joint_transform(0, value[0], 0, -M_PI_2);

//     // 关节1: Revolute (theta = value[1])
//     T[1] = joint_transform(value[1], 0, 0, -M_PI_2);

//     // 关节2: Revolute (theta = value[2])
//     T[2] = joint_transform(value[2], 0, 325.9, M_PI);

//     // 关节3: Revolute (theta = value[3])
//     T[3] = joint_transform(value[3], 59.6, 239.78, M_PI);

//     // 关节4: Revolute (theta = value[4] + pi/2)
//     T[4] = joint_transform(value[4] + M_PI_2, 59.53, 0, M_PI_2);

//     // 关节5: Revolute (theta = value[5] + pi/2)
//     T[5] = joint_transform(value[5] - M_PI_2, 66.14, 0, M_PI_2);

//     // 关节6: Revolute (theta = value[6])
//     T[6] = joint_transform(value[6], 104.5, 0, 0);

//     // 计算总变换矩阵
//     Matrix4x4 T_total = T[0];
//     for (int i = 1; i < 7; i++) {
//         T_total = matrix_mult(T_total, T[i]);
//     }

//     // 提取位置
//     Pose pose;
//     pose.x = T_total.data[0][3];
//     pose.y = T_total.data[1][3];
//     pose.z = T_total.data[2][3];

//     // 提取欧拉角 (Z-Y-X顺序，yaw-pitch-roll)
//     float r31 = T_total.data[2][0];
//     float r11 = T_total.data[0][0];
//     float r21 = T_total.data[1][0];
//     float r32 = T_total.data[2][1];
//     float r33 = T_total.data[2][2];

//     pose.pitch = asinf(-r31);
//     float cp = cosf(pose.pitch);

//     if (fabsf(cp) > 1e-6) {
//         pose.roll = atan2f(r32 / cp, r33 / cp);
//         pose.yaw = atan2f(r21 / cp, r11 / cp);
//     }
//     else {
//         // 万向锁处理
//         pose.roll = 0;
//         pose.yaw = atan2f(-T_total.data[0][1], T_total.data[1][1]);
//     }

//     return pose;
// }

Matrix4x4 matrix_mult(Matrix4x4 a, Matrix4x4 b)
{
    Matrix4x4 result;
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            result.data[i][j] = 0;
            for (int k = 0; k < 4; k++) {
                result.data[i][j] += a.data[i][k] * b.data[k][j];
            }
        }
    }
    return result;
}

Matrix4x4 joint_transform(float theta, float d, float a, float alpha)
{
    Matrix4x4 T;
    float ct = cosf(theta);
    float st = sinf(theta);
    float ca = cosf(alpha);
    float sa = sinf(alpha);

    T.data[0][0] = ct;
    T.data[0][1] = -st * ca;
    T.data[0][2] = st * sa;
    T.data[0][3] = a * ct;

    T.data[1][0] = st;
    T.data[1][1] = ct * ca;
    T.data[1][2] = -ct * sa;
    T.data[1][3] = a * st;

    T.data[2][0] = 0;
    T.data[2][1] = sa;
    T.data[2][2] = ca;
    T.data[2][3] = d;

    T.data[3][0] = T.data[3][1] = T.data[3][2] = 0;
    T.data[3][3] = 1;
    return T;
}

/// @brief  机械臂任务函数
/// @param pvParameters
extern "C" void arm_task(void const *pvParameters)
{
    osDelay(ARM_TASK_INIT_TIME);  // 等待初始化
    init_arm_ctrls();
    robotMode = get_robot_present_mode();  // 获取机器人模式指针
    rc_p = get_remote_control_point();     // 获取遥控器数据和NUC数据指针
    // 获取NUC数据指针
    // nuc_p_1 = get_arm_serial_down_message_point_1();
    // nuc_p_4 = get_arm_serial_down_message_point_4();
    remoteControl_p = get_usart_remote_control_p();
    custom_robot_p = get_custom_robot_P();
    while (1) {
        CAN_board_send();  // 发送双板通讯数据
        motor_reenable();  // 执行电机使能逻辑

#    ifdef ARM_WITH_NUC
        // cal_suction_pos(armCtrl);
#    endif
        get_arm_control_sig();
        update_gripper_torque();
        
        // 更新MIT积分控制
        update_mit_integral();
        
#    ifdef ARM_WITH_NUC

    static uint8_t tau_g_send_div = 0;
    if (++tau_g_send_div >= 5) {
        tau_g_send_div = 0;
        send_arm_angles_to_nuc();
    }

    float tau_g[7];
    if (tau_g_is_available() && tau_g_is_fresh(50)) {
        tau_g_get(tau_g);
        for (uint8_t i = 1; i <= 6; i++) {
            // 叠加MIT积分补偿力矩
            arm_motor[i].setTargetTorque(tau_g[i] + mit_integral_state[i].mit_int_tor);
            last_mit_int_tor[i] = mit_integral_state[i].mit_int_tor;
        }
    }
    else {
        // 没有tau_g时，仅使用MIT积分力矩
        for (uint8_t i = 1; i <= 6; i++) {
            fp32 current_torque = arm_motor[i].getTargetTorque();
            fp32 base_torque = current_torque - last_mit_int_tor[i];
            arm_motor[i].setTargetTorque(base_torque + mit_integral_state[i].mit_int_tor);
            last_mit_int_tor[i] = mit_integral_state[i].mit_int_tor;
        }
    }

#    else
        // 非ARM_WITH_NUC模式下，直接应用MIT积分力矩
        for (uint8_t i = 1; i <= 6; i++) {
            fp32 current_torque = arm_motor[i].getTargetTorque();
            fp32 base_torque = current_torque - last_mit_int_tor[i];
            arm_motor[i].setTargetTorque(base_torque + mit_integral_state[i].mit_int_tor);
            last_mit_int_tor[i] = mit_integral_state[i].mit_int_tor;
        }
#    endif
#    ifdef ARM_WITH_NUC
        if (armMode != STORE_TEM) calc_motor_angle(armCtrl, suctionPos.wantedPos);
#    endif
        CAN_cmd_arm_all(0);
        cmd_hinge_motor(); // 计算铰链电机给定电压并发送
        if (!isHingeInit) whether_hinge_stop();
        osDelay(ARM_TASK_CTRL_TIME);  // 阻塞线程
    }
}
#endif
