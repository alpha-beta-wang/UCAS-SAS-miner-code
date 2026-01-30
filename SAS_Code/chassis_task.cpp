#include "chassis_task.h"

/**************************控制量结构体*******************/
// 机器人控制量
struct robotControl_t
{
    fp32 vx, vy, w;
    first_order_filter_type_t vx_filter, vy_filter, w_filter;
    fp32 gimbalAngleFromChassis;  // 云台相对于最初的角度，逆时针为正方向。单位弧度。
    int16_t nowYawECD;            // 目前的ECD
};

// 底盘电机控制
struct MotorControl_t
{
    pid_type_def vpid;
    fp32 presentMotorSpeed;
    fp32 wantedMotorSpeed;
    int16_t giveCurrent;
};
/*************************用于控制的全局变量****************/
int test_chassis = 0;
int test_mode = 0;
uint8_t data_key = 0;
static int8_t zeroCurrentMark;  // 当离线时，直接发送零电流的时候
static struct MotorControl_t driveMotor[4];
static const RC_ctrl_t *rc_p;                       // 遥控器位置指针，需要初始化
static const NUC_can_cmd_decoded_t *nuc_p;          // NUC数据位置
static const remote_control_t *remoteControl_p;     // 图传链路控制
static const ext_game_robot_state_t *robot_status;  // 机器人ID
static const custom_robot_data_t *custom_robot_p;
static const uint8_t *robotMode;  // 机器人模式
static struct robotControl_t robotTotalSpeedControl;
static int16_t vx_channel, vy_channel, w_channel;  // 遥控器deadband limit后输出的值
#ifndef MINER_ARM
static fp32 motor_speed_pid[3] = {
    M3508_MOTOR_SPEED_PID_KP, M3508_MOTOR_SPEED_PID_KI, M3508_MOTOR_SPEED_PID_KD};  // PID 初始化参数
#endif
static betweenTwoSTM_t *betweenTwoSTMMessage_p;

#ifdef WITH_REFEREE
fp32 powerNow;                  // 上一次裁判系统读到的底盘总功率
fp32 bufferNow = 60.0f;         // 当前剩余的缓冲能量
fp32 totalCurrentLimit = 0.0f;  // 底盘电流上限
#endif

static void PIDs_init(void)
{
    int i;
    for (i = 0; i < 4; i++) {
#ifndef MINER_ARM
        PID_init(&(driveMotor[i].vpid),
                 PID_POSITION,
                 motor_speed_pid,
                 M3508_MOTOR_SPEED_PID_MAX_OUT,
                 M3508_MOTOR_SPEED_PID_MAX_IOUT);
#endif
    }
}

static void Filters_init(void)
{
    const static fp32 chassis_v_order_filter[1] = {CHASSIS_ACCEL_SPEED_NUM};
    const static fp32 chassis_w_order_filter[1] = {CHASSIS_ACCEL_W_NUM};
    /*#ifdef MINER_GIMBAL_CHASSIS
    const static fp32 chassisM3508SpeedFilter[1] = {M3508_MOTOR_SPEED_FILTER};
    #endif*/
    first_order_filter_init(&(robotTotalSpeedControl.vx_filter), CHASSIS_CONTROL_TIME_MS, chassis_v_order_filter);
    first_order_filter_init(&(robotTotalSpeedControl.vy_filter), CHASSIS_CONTROL_TIME_MS, chassis_v_order_filter);
    first_order_filter_init(&(robotTotalSpeedControl.w_filter), CHASSIS_CONTROL_TIME_MS, chassis_w_order_filter);
}

static void first_order_filt()
{
    first_order_filter_cali(&robotTotalSpeedControl.vx_filter, robotTotalSpeedControl.vx);
    first_order_filter_cali(&robotTotalSpeedControl.vy_filter, robotTotalSpeedControl.vy);
    first_order_filter_cali(&robotTotalSpeedControl.w_filter, robotTotalSpeedControl.w);
    robotTotalSpeedControl.vx = robotTotalSpeedControl.vx_filter.out;
    robotTotalSpeedControl.vy = robotTotalSpeedControl.vy_filter.out;
    robotTotalSpeedControl.w = robotTotalSpeedControl.w_filter.out;
}

static void analyse_total_control(void)  // 通过遥控器和键盘参数设置速度。当键盘输出量为0时，通过遥控器摇杆确定速度。
{
    zeroCurrentMark = 0;
    robotTotalSpeedControl.vx = 0;
    robotTotalSpeedControl.vy = 0;
    robotTotalSpeedControl.w = 0;
    if (*robotMode == ROBOT_STATE_POWERLESS) zeroCurrentMark = 1;
    if (*robotMode == ROBOT_STATE_POWERLESS) {
        robotTotalSpeedControl.vx = 0;
        robotTotalSpeedControl.vy = 0;
        robotTotalSpeedControl.w = 0;
        return;
    }
#ifdef MINER_GIMBAL_CHASSIS
    else {
        if (betweenTwoSTMMessage_p->whetherKeyChange) {
            if (!betweenTwoSTMMessage_p->chassisOrArm) {
                if (betweenTwoSTMMessage_p->keyboard_value & CHASSIS_FORTH)  // 前
                    robotTotalSpeedControl.vx = CHASSIS_KEYBOARD_SPEED;
                if (betweenTwoSTMMessage_p->keyboard_value & CHASSIS_BACK)  // 后
                    robotTotalSpeedControl.vx = -CHASSIS_KEYBOARD_SPEED;
                if (betweenTwoSTMMessage_p->keyboard_value & CHASSIS_LEFT_MOVE)  // 左
                    robotTotalSpeedControl.vy = CHASSIS_KEYBOARD_SPEED;
                if (betweenTwoSTMMessage_p->keyboard_value & CHASSIS_RIGHT_MOVE)  // 右
                    robotTotalSpeedControl.vy = -CHASSIS_KEYBOARD_SPEED;
                if (betweenTwoSTMMessage_p->keyboard_value & CHASSIS_RIGHT_ROTATE)  // 右旋
                    robotTotalSpeedControl.w = -CHASSIS_KEYBOARD_OMEGA;
                if (betweenTwoSTMMessage_p->keyboard_value & CHASSIS_LEFT_ROTATE)  // 左旋
                    robotTotalSpeedControl.w = CHASSIS_KEYBOARD_OMEGA;
            }
        } else {
            betweenTwoSTMMessage_deadband_limit(
                betweenTwoSTMMessage_p->rc_ch[RC_CHASSIS_X], vx_channel, CHASSIS_RC_DEADLINE);
            if (switch_is_mid(betweenTwoSTMMessage_p->switch_A)) {
                rc_deadband_limit(betweenTwoSTMMessage_p->rc_ch[RC_CHASSIS_Y_OR_W], w_channel, CHASSIS_RC_DEADLINE);
                vy_channel = 0;
            } else if (switch_is_up(betweenTwoSTMMessage_p->switch_A)) {
                betweenTwoSTMMessage_deadband_limit(
                    betweenTwoSTMMessage_p->rc_ch[RC_CHASSIS_Y_OR_W], vy_channel, CHASSIS_RC_DEADLINE);
                w_channel = 0;
            }
            if (!switch_is_down(betweenTwoSTMMessage_p->switch_A)) {
                robotTotalSpeedControl.vx = vx_channel * CHASSIS_SPEED_RC;
                robotTotalSpeedControl.vy = -vy_channel * CHASSIS_SPEED_RC;
                robotTotalSpeedControl.w = -w_channel * CHASSIS_OMEGA_RC;
            }
        }
    }
#endif
}

#ifndef MINER_ARM
static void refresh_ECD(void)  // 更新当前云台yawECD值和弧度制的值，实现云台坐标系控制以及小陀螺
{
/*#ifdef MINER
robotTotalSpeedControl.gimbalAngleFromChassis=(fp32)betweenTwoSTMMessage_p->yawAngle*PI/(fp32)INT16_MAX-*yawAngle_p-initYawMid;
#else*/
    robotTotalSpeedControl.gimbalAngleFromChassis = get_DM_motor_measure_point(14)->para.pos;
    /*#endif*/
}
#endif

static void calc_wheel_rpm(void)  // 计算轮子转动速度(rpm)
{
    fp32 sin_yaw, cos_yaw;
    fp32 vx, vy, w;
    sin_yaw = arm_sin_f32(robotTotalSpeedControl.gimbalAngleFromChassis);
    cos_yaw = arm_cos_f32(robotTotalSpeedControl.gimbalAngleFromChassis);
    // 将云台坐标系速度转化为底盘坐标系速度。坐标系变换
    // #ifndef MINER_GIMBAL_CHASSIS
    vx = cos_yaw * robotTotalSpeedControl.vx - sin_yaw * robotTotalSpeedControl.vy;
    vy = sin_yaw * robotTotalSpeedControl.vx + cos_yaw * robotTotalSpeedControl.vy;
    // #else
    // vx = robotTotalSpeedControl.vx;
    // vy = robotTotalSpeedControl.vy;
    // #endif
    w = robotTotalSpeedControl.w;
#ifdef OMNIDIRECTIONAL_WHEELS
    fp32 vw = CHASSIS_R * w;
    driveMotor[0].wantedMotorSpeed = ((vx - vw) * CHASSIS_THETA - (vy + vw) * CHASSIS_THETA) / WHEEL_PERIMETER;
    driveMotor[1].wantedMotorSpeed = -((vx + vw) * CHASSIS_THETA + (vy + vw) * CHASSIS_THETA) / WHEEL_PERIMETER;
    driveMotor[2].wantedMotorSpeed = -((vx + vw) * CHASSIS_THETA - (vy - vw) * CHASSIS_THETA) / WHEEL_PERIMETER;
    driveMotor[3].wantedMotorSpeed = ((vx - vw) * CHASSIS_THETA + (vy - vw) * CHASSIS_THETA) / WHEEL_PERIMETER;
#endif
#ifdef MECANUM_WHEELS
    driveMotor[0].wantedMotorSpeed = (vx - vy - w * CHASSIS_RX_ADD_RY) / WHEEL_PERIMETER;
    driveMotor[1].wantedMotorSpeed = (-vx - vy - w * CHASSIS_RX_ADD_RY) / WHEEL_PERIMETER;
    driveMotor[2].wantedMotorSpeed = (-vx + vy - w * CHASSIS_RX_ADD_RY) / WHEEL_PERIMETER;
    driveMotor[3].wantedMotorSpeed = (vx + vy - w * CHASSIS_RX_ADD_RY) / WHEEL_PERIMETER;
#endif
}

static void calc_give_current(void)  // pid 计算电流
{
    uint8_t i;
    for (i = 0; i < 4; i++) {
        driveMotor[i].presentMotorSpeed = get_motor_measure_point(i + CHASSIS_LF_M)->speed_rpm /
                                          M3508_K;  // 获取电机转速
        PID_calc(&(driveMotor[i].vpid), driveMotor[i].presentMotorSpeed, driveMotor[i].wantedMotorSpeed);  // pid计算
        driveMotor[i].giveCurrent = driveMotor[i].vpid.out;  // pid的输出就是驱动电流
    }
}

#ifdef STM_STUDIO_POWER_CONTROL
fp32 scale;
uint16_t powerLimit;
#endif

#ifdef WITH_REFEREE

static void power_control(void)  // 2.3，对计算得到的发送电流进行进一步的功率控制
{
    get_chassis_power_and_buffer(&powerNow, &bufferNow);  // 从裁判系统获取当前功率和缓冲能量

#    ifndef STM_STUDIO_POWER_CONTROL
    uint16_t powerLimit;
#    endif
    get_power_limit(&powerLimit);  // 从裁判系统读取当前功率上限
    powerLimit -= 4;
    fp32 halfPowerLimit;  // 功率转折点，
    halfPowerLimit = (fp32)powerLimit / 3;
    fp32 totalCurrentAfterPID = 0.0f;  // 经过上一步PID计算之后得到的想要发送的底盘总电流
    uint8_t i;
    for (i = 0; i < 4; i++) {
        int16_t absCurrent;
        abss(driveMotor[i].giveCurrent, absCurrent);
        totalCurrentAfterPID += absCurrent;
    }
    if (bufferNow > DANGEROUS_BUFFER)  // 如果还没有碰到危险线
        totalCurrentLimit = ((fp32)powerLimit + (bufferNow - DANGEROUS_BUFFER) / COMMUNICATING_PERIOD_S) / VOLTAGE *
                            CURRENT_TO_DATA;
    else  // 如果已经碰到危险线，那就老老实实用最大功率
        totalCurrentLimit = (fp32)powerLimit / VOLTAGE * CURRENT_TO_DATA;
    // 下面根据上限提出的要求按需缩放发送电流

    if (totalCurrentAfterPID > totalCurrentLimit) {
#    ifndef STM_STUDIO_POWER_CONTROL
        fp32 scale = totalCurrentLimit / totalCurrentAfterPID;
#    else
        scale = totalCurrentLimit / totalCurrentAfterPID;
#    endif
        uint8_t i;
        for (i = 0; i < 4; i++) driveMotor[i].giveCurrent *= scale;
    }
}
#endif

void chassis_task(void const *pvParameters)
{
    osDelay(CHASSIS_TASK_INIT_TIME);  // 等待电机初始化
    PIDs_init();                      // 初始化PID
    Filters_init();
    nuc_p = get_nuc_control_point();
    remoteControl_p = get_usart_remote_control_p();
    custom_robot_p = get_custom_robot_P();

#ifdef MINER_GIMBAL_CHASSIS
    betweenTwoSTMMessage_p = get_between_two_STM_message_point();
    data_key = betweenTwoSTMMessage_p->whetherKeyChange;
    robotMode = &(betweenTwoSTMMessage_p->robotMode);
    test_mode = betweenTwoSTMMessage_p->robotMode;
/*yawAngle_p=get_INS_angle_point();
initYawMid=(fp32)betweenTwoSTMMessage_p->yawAngle*PI/(fp32)INT16_MAX-*yawAngle_p;*/
#endif

    while (1) {
        analyse_total_control();
#ifndef MINER_ARM
        refresh_ECD();
#else
#endif
        // robot_id_for_test=RobotStatus.robot_id;

        first_order_filt();
        calc_wheel_rpm();
        calc_give_current();

#ifdef WITH_REFEREE
        power_control();
#endif
#ifdef ZERO_CURRENT_SAFE_CHASSIS
        zeroCurrentMark = 1;
#endif

#ifndef MINER_ARM
        if (zeroCurrentMark)
            CAN_cmd_chassis(0, 0, 0, 0);  // 发送零电流
        else
            CAN_cmd_chassis(driveMotor[0].giveCurrent,
                            driveMotor[1].giveCurrent,
                            driveMotor[2].giveCurrent,
                            driveMotor[3].giveCurrent);  // 正常控制电机
#endif

        osDelay(CHASSIS_CONTROL_TIME_MS);
    }
}
