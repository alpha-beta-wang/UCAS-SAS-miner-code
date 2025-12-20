#include "arm_task.h"

#ifdef MINER_ARM

float testangle1 = 0.0;
float testangle2 = 0.0;
float testangle3 = 0.0;
float testangle4 = 0.0;
float testangle5 = 0.0;
float testangle6 = 0.0;
float Testangle1 = 0.0;
float Testangle2 = 0.0;
float Testangle3 = 0.0;
float Testangle4 = 0.0;
float Testangle5 = 0.0;
float Testangle6 = 0.0;

uint8_t err[7] = {0}; // 电机错误码

uint8_t enableArm_NOT_HAL_OK[7] = {2, 2, 2, 2, 2, 2, 2};
uint8_t can_cmd_HAL_OK[7] = {2, 2, 2, 2, 2, 2, 2};

// 机械臂电机控制结构体
struct armMotorCtrl_t
{
    // 电机状态
    uint8_t state;   // 电机状态码，1为使能，其他错误
    uint8_t T_Rotor; // DM电机绕组温度
    // rads
    fp32 angle;
    fp32 delta_angle;
    fp32 wantedAngle;
    fp32 wantedSpeed; // MIT模式下暂时设置为0，用以反向约束
    fp32 tor;         // 前馈力矩
    fp32 mit_int;     // MIT积分累计
    fp32 mit_int_tor; // MIT积分输出
    // 控制量
    uint8_t ctrl_mode; // 电机控制模式，
    uint8_t zeroVoltMark;
    DM_motor_tmp tmp;
    fp32 mit_kp;
    fp32 mit_kd;
    fp32 mit_ki;
    fp32 mit_int_limit; // MIT积分输出限幅
};
// 吸盘位置
struct armPosition
{
    Pose nowPos;
    Pose wantedPos;
    Pose deltaPos;
} suctionPos;

struct armMotorCtrl_t armCtrl[7];
static hingeMotorCtrl_t hingeCtrl;

static const uint8_t *robotMode;
static arm_mode armMode;

fp32 last_motor_enable_time = 0.0f; // 机械臂任务开始时间

static uint8_t controller; // 是1否0使用自定义控制器
static uint8_t isPumpOn;   // 吸盘泵状态

uint8_t chassisOrArm; // 用于键鼠信号的底盘与机械臂隔离，1表示键鼠控制机械臂
// uint8_t whetherKeyChange;//双板通讯的键鼠信号是否改变

// 控制指针
static const RC_ctrl_t *rc_p;           // 遥控器位置指针，需要初始化
static const SerialArm_down_t *nuc_p_1; // NUC数据位置。机械臂解算
static const SerialArm_down_t *nuc_p_4; // NUC数据位置。机械臂解算
static SerialArm_down_t to_nuc_1;
static SerialArm_down_t to_nuc_4;
static const remote_control_t *remoteControl_p; // 图传链路控制
static const custom_robot_data_t *custom_robot_p;

static fp32 hingePID[3] = {M3508_HINGE_ARM_MOTOR_SPEED_PID_KP, M3508_HINGE_ARM_MOTOR_SPEED_PID_KI, M3508_HINGE_ARM_MOTOR_SPEED_PID_KD};

typedef struct
{
    fp32 LastP; // 上次估算协方差 初始化值为0.02
    fp32 Now_P; // 当前估算协方差 初始化值为0
    fp32 out;   // 卡尔曼滤波器输出 初始化值为0
    fp32 Kg;    // 卡尔曼增益 初始化值为0
    fp32 Q;     // 过程噪声协方差 初始化值为0.00001
    fp32 R;     // 观测噪声协方差 初始化值为0.00003
} KFP_t;        // Kalman Filter parameter

KFP_t kfpArmWantAgl[7] = {{0.02, 0, 0, 0.9, 0.0001, 0.0003}};

static fp32 kalmanFilter(KFP_t *kfp, fp32 input)
{
    // 预测协方差方程：k时刻系统估算协方差 = k-1时刻的系统协方差 + 过程噪声协方差
    kfp->Now_P = kfp->LastP + kfp->Q;
    // 卡尔曼增益方程：卡尔曼增益 = k时刻系统估算协方差 / （k时刻系统估算协方差 + 观测噪声协方差）
    kfp->Kg = kfp->Now_P / (kfp->Now_P + kfp->R);

    // 更新最优值方程：k时刻状态变量的最优值 = 状态变量的预测值 + 卡尔曼增益 * （测量值 - 状态变量的预测值）
    kfp->out = kfp->out + kfp->Kg * (input - kfp->out); // 因为这一次的预测值就是上一次的输出值
    // 更新协方差方程: 本次的系统协方差付给 kfp->LastP 威下一次运算准备。
    kfp->LastP = (1 - kfp->Kg) * kfp->Now_P;
    return kfp->out;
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
    deadband_limit(hingeCtrl.nowSpeed, nowHingeSpeed, HINGE_MOTOR_SPEED_DEADLINE);
    nowHingeSpeed = fabs(nowHingeSpeed);
    wait++;
    if (wait > 80)
    { // 非阻塞式延时启动，防止上电瞬间误判
        if (isSwitch == 0 && nowHingeSpeed > HINGE_MOTOR_SPEED_DEADLINE)
            isSwitch = 1;
        else if (isSwitch == 1 && nowHingeSpeed == 0.0f)
        {
            isSwitch = 0;
            hingeCtrl.isInit = 1;
            hingeCtrl.wantedSpeed = 0;
            hingeCtrl.revolutions = 0;
            wait = 0;
        }
        if (nowHingeSpeed < HINGE_MOTOR_SPEED_DEADLINE) // 连续停止检测，不关心电机是否运动过，用于若一开始就在限位附近
            stop++;
        else
            stop = 0;
        if (stop > 10)
        {
            isSwitch = 0;
            hingeCtrl.isInit = 1;
            hingeCtrl.wantedSpeed = 0;
            hingeCtrl.revolutions = 0;
            wait = 0;
        }
    }
}

/// @brief 铰链电机给定电压计算
static void calc_give_volt(void)
{
    PID_calc(&(hingeCtrl.spdPID), hingeCtrl.nowSpeed, hingeCtrl.wantedSpeed);
    hingeCtrl.giveVolt = hingeCtrl.spdPID.out;
}

/// @brief  发送所有机械臂电机控制命令
/// @param interval can发送间隔
static void CAN_cmd_all(uint32_t interval)
{
    // CAN_cmd_arm_motor(1, armCtrl[1].wantedAngle, armCtrl[1].zeroVoltMark ? 0 : DM10010_MOTOR_SPD_MAX);
    for (uint8_t i = 1; i <= 6; i++)
    {
        fp32 torque_cmd = armCtrl[i].tor + armCtrl[i].mit_int_tor;
        limit_angle(torque_cmd, torque_cmd, -armCtrl[i].tmp.TMAX, armCtrl[i].tmp.TMAX);

        can_cmd_HAL_OK[i] = CAN_cmd_arm_motor_MIT(i, armCtrl[i].tmp, armCtrl[i].wantedAngle, armCtrl[i].wantedSpeed,
                                                  armCtrl[i].mit_kp, armCtrl[i].mit_kd, armCtrl[i].tor);
        osDelay(interval);
    }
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
    controller = 1; // 启用自定义控制器
    isPumpOn = 0;
    chassisOrArm = 1; // 初始化为机械臂
    // whetherKeyChange = 0;
    laser_off();

    // 机械臂控制参量初始化
    for (uint8_t i = 1; i <= 6; i++)
    {
        armCtrl[i].angle = 0;
        armCtrl[i].delta_angle = 0;
        armCtrl[i].wantedAngle = 0;
        armCtrl[i].wantedSpeed = 0;
        armCtrl[i].tor = 0;
        armCtrl[i].ctrl_mode = MIT_MODE_CAN_BAIS;
        armCtrl[i].zeroVoltMark = 0;
        armCtrl[i].mit_int = 0;
        armCtrl[i].mit_int_tor = 0;
        armCtrl[i].mit_int_limit = 0;

        if (i == 1)
        {
            armCtrl[i].tmp.PMAX = DM10010_MOTOR_PMAX;
            armCtrl[i].tmp.VMAX = DM10010_MOTOR_VMAX;
            armCtrl[i].tmp.TMAX = DM10010_MOTOR_TMAX;
            armCtrl[i].mit_kp = DM10010_MOTOR_MIT_KP;
            armCtrl[i].mit_kd = DM10010_MOTOR_MIT_KD;
            armCtrl[i].mit_ki = DM10010_MOTOR_MIT_KI;
            armCtrl[i].mit_int_limit = DM10010_MOTOR_MIT_INT_LIMIT;
        }
        else if (i == 2)
        {
            armCtrl[i].tmp.PMAX = DM8009_MOTOR_PMAX;
            armCtrl[i].tmp.VMAX = DM8009_MOTOR_VMAX;
            armCtrl[i].tmp.TMAX = DM8009_MOTOR_TMAX;
            armCtrl[i].mit_kp = DM8009_MOTOR_MIT_KP;
            armCtrl[i].mit_kd = DM8009_MOTOR_MIT_KD;
            armCtrl[i].mit_ki = DM8009_MOTOR_MIT_KI;
            armCtrl[i].mit_int_limit = DM8009_MOTOR_MIT_INT_LIMIT;
        }
        else
        {
            armCtrl[i].tmp.PMAX = DM4310_MOTOR_PMAX;
            armCtrl[i].tmp.VMAX = DM4310_MOTOR_VMAX;
            armCtrl[i].tmp.TMAX = DM4310_MOTOR_TMAX;
            armCtrl[i].mit_kp = DM4310_MOTOR_MIT_KP;
            armCtrl[i].mit_kd = DM4310_MOTOR_MIT_KD;
            armCtrl[i].mit_ki = DM4310_MOTOR_MIT_KI;
            armCtrl[i].mit_int_limit = DM4310_MOTOR_MIT_INT_LIMIT;
        }
    }

    // 向电机写入寄存器参数，设置模式
    // for (uint8_t j = 0; j < 3; j++)
    //     for (uint8_t i = 1; i <= 6; i++)
    //     {
    //         CAN_cmd_arm_motor_write_reg(i, 10, MIT_MODE_ID_WRITE_REG, 0, 0, 0);
    //         osDelay(10);
    //     }

    // 机械臂电机使能初始化
    for (uint8_t i = 1; i <= 6; i++)
    {
        uint8_t retryCnt = 0;
        do
        {
            enableArm_NOT_HAL_OK[i] = CAN_cmd_arm_motor_enable(i, MIT_MODE_CAN_BAIS);

            osDelay(10); // 等待电机响应

            const DM_motor_measure_t *dm_motor_feedback;
            dm_motor_feedback = get_DM_motor_measure_point(i + GIMBAL_ARM_M1 - 1);
            armCtrl[i].state = dm_motor_feedback->para.state;

            retryCnt++;

        } while (armCtrl[i].state != 1 && retryCnt < ARM_MOTOR_INIT_MAX_RETRY);
    }

    suctionPos.wantedPos = suctionPos.nowPos;     // 防止上电突然移动
    hingeCtrl.wantedSpeed = HINGE_ARM_SPD_MAX_RC; // 铰链自动上升到最高点
    hingeCtrl.zeroCurrentMark = 0;
    hingeCtrl.isInit = 0;
    PID_init(&(hingeCtrl.spdPID), PID_POSITION, hingePID, HINGE_VOLT_MAX_OUT, HINGE_VOLT_MAX_IOUT);
    PID_clear(&(hingeCtrl.spdPID));
    CAN_cmd_all(100);
}

/// @brief 获取电机反馈数据
void refresh_motor_angle(void)
{
    static int8_t rotate = 0;
    const DM_motor_measure_t *dm_motor_feedback;
    for (uint8_t i = 1; i <= 6; i++)
    {
        dm_motor_feedback = get_DM_motor_measure_point(i + GIMBAL_ARM_M1 - 1);
        armCtrl[i].angle = dm_motor_feedback->para.pos;
        armCtrl[i].state = dm_motor_feedback->para.state;
        armCtrl[i].T_Rotor = dm_motor_feedback->para.Tcoil;
        err[i] = armCtrl[i].state;
    }
    hingeCtrl.ecd = get_motor_measure_point(GIMBAL_ARM_LIFTING_M)->ecd;
    hingeCtrl.nowSpeed = get_motor_measure_point(GIMBAL_ARM_LIFTING_M)->speed_rpm;
    // 基于ecd实现圈数计算
    if (hingeCtrl.isInit)
    {
        if (rotate == 0 && hingeCtrl.ecd > HINGE_ECD_EDGE) // 若ecd跨过某个“大数”，设置标志
            rotate = 1;
        else if (rotate && hingeCtrl.ecd < HINGE_ECD_EDGE)
        { // 设置的标志位 + ecd变小，说明转过了一圈
            rotate = 0;
            if (hingeCtrl.nowSpeed > 0)
                hingeCtrl.revolutions--;
            else if (hingeCtrl.nowSpeed < 0)
                hingeCtrl.revolutions++;
        }
    }
}

/// @brief 机械臂电机重新使能
void motor_reenable(void)
{
    for (uint8_t i = 1; i <= 6; i++)
    {
        if (armCtrl[i].state != 1 && armCtrl[i].T_Rotor < 80) // 电机失能且温度正常
            CAN_cmd_arm_motor_enable(i, MIT_MODE_CAN_BAIS);
    }
}

/// @brief 计算MIT积分前馈补偿力矩
static void update_mit_integral(void)
{
    const fp32 dt = ARM_TASK_CTRL_PERIOD_S;
    const fp32 deadband = ARM_MIT_INT_DEADBAND_RAD;
    const fp32 leak_rate = ARM_MIT_INT_LEAK_RATE;
    for (uint8_t i = 1; i <= 6; i++)
    {
        armCtrl[i].mit_int_tor = 0.0f;

        if (armCtrl[i].mit_ki <= 0.0f || armCtrl[i].ctrl_mode != MIT_MODE_CAN_BAIS || armCtrl[i].zeroVoltMark || armCtrl[i].state != 1)
        {
            armCtrl[i].mit_int = 0.0f;
            continue;
        }

        fp32 error = armCtrl[i].wantedAngle - armCtrl[i].angle;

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
                armCtrl[i].mit_int *= decay;
        }
        else
        {
            // 抗饱和：若总力矩已饱和且误差会继续把输出推向饱和方向，则暂停积分（可选泄放）
            fp32 torque_i = armCtrl[i].mit_int * armCtrl[i].mit_ki;
            fp32 torque_total = armCtrl[i].tor + torque_i;
            uint8_t saturated = (fabsf(torque_total) >= armCtrl[i].tmp.TMAX);
            if (!saturated || (error * torque_total) <= 0.0f)
            {
                armCtrl[i].mit_int += error * dt;
            }
            else if (leak_rate > 0.0f)
            {
                armCtrl[i].mit_int *= decay;
            }
        }

        // 积分输出限幅（并考虑前馈力矩占用的余量，保证总输出不会因为积分项而撞TMAX）
        fp32 torque_limit = (armCtrl[i].mit_int_limit > 0.0f) ? armCtrl[i].mit_int_limit : armCtrl[i].tmp.TMAX;
        if (torque_limit > armCtrl[i].tmp.TMAX)
            torque_limit = armCtrl[i].tmp.TMAX;
        fp32 headroom = armCtrl[i].tmp.TMAX - fabsf(armCtrl[i].tor);
        if (headroom < 0.0f)
            headroom = 0.0f;
        if (torque_limit > headroom)
            torque_limit = headroom;
        if (torque_limit <= 0.0f)
        {
            armCtrl[i].mit_int = 0.0f;
            continue;
        }

        fp32 max_int = torque_limit / armCtrl[i].mit_ki;
        limit_angle(armCtrl[i].mit_int, armCtrl[i].mit_int, -max_int, max_int);
        armCtrl[i].mit_int_tor = armCtrl[i].mit_int * armCtrl[i].mit_ki;
    }
}

void cmd_to_nuc_DMangle(struct armMotorCtrl_t motor[])
{
    SerialArm_down_formated_t data1;
    to_nuc_1.joint14 = motor[1].angle;
    to_nuc_1.joint25 = motor[2].angle;
    to_nuc_1.joint36 = motor[3].angle;
    SerialArm_down_encode(to_nuc_1, data1);
    SerialArm_down_formated_t data2;
    to_nuc_4.joint14 = motor[4].angle;
    to_nuc_4.joint25 = motor[5].angle;
    to_nuc_4.joint36 = motor[6].angle;
    SerialArm_down_encode(to_nuc_4, data2);
    CAN_cmd_serialArmUp_1(&data1);
    CAN_cmd_serialArmUp_2(&data2);
}

void calc_motor_angle(struct armMotorCtrl_t motor[], Pose deltaPos)
{
    SerialArm_up_formated_t data;
    SerialArm_up_encode(deltaPos, &data);
    CAN_cmd_serialArmUp(&data);
    motor[1].wantedAngle = nuc_p_1->joint14;
    motor[2].wantedAngle = nuc_p_1->joint25;
    motor[3].wantedAngle = nuc_p_1->joint36;
    motor[4].wantedAngle = nuc_p_4->joint14;
    motor[5].wantedAngle = nuc_p_4->joint25;
    motor[6].wantedAngle = nuc_p_4->joint36;
    limit_angle(armCtrl[1].wantedAngle, armCtrl[1].wantedAngle, MOTOR_1_MIN_LIMIT_ANGLE, MOTOR_1_MAX_LIMIT_ANGLE);
    limit_angle(armCtrl[2].wantedAngle, armCtrl[2].wantedAngle, MOTOR_2_MIN_LIMIT_ANGLE, MOTOR_2_MAX_LIMIT_ANGLE);
    limit_angle(armCtrl[3].wantedAngle, armCtrl[3].wantedAngle, MOTOR_3_MIN_LIMIT_ANGLE, MOTOR_3_MAX_LIMIT_ANGLE);
    limit_angle(armCtrl[4].wantedAngle, armCtrl[4].wantedAngle, MOTOR_4_MIN_LIMIT_ANGLE, MOTOR_4_MAX_LIMIT_ANGLE);
    limit_angle(armCtrl[5].wantedAngle, armCtrl[5].wantedAngle, MOTOR_5_MIN_LIMIT_ANGLE, MOTOR_5_MAX_LIMIT_ANGLE);
    limit_angle(armCtrl[6].wantedAngle, armCtrl[6].wantedAngle, MOTOR_6_MIN_LIMIT_ANGLE, MOTOR_6_MAX_LIMIT_ANGLE);
}

// 方位控制
void get_direction_control(fp32 dx_axis, fp32 dy_axis, fp32 dz_axis)
{
    // 限位
    if (suctionPos.wantedPos.z >= SUCTION_MAX_Z && dz_axis > 0)
    {
    }
    else if (suctionPos.wantedPos.z <= SUCTION_MIN_Z && dz_axis < 0)
    {
    }
#ifdef ARM_WITH_NUC
    suctionPos.deltaPos.x = dx_axis;
    suctionPos.deltaPos.y = dy_axis;
    suctionPos.deltaPos.z = dz_axis;
    suctionPos.deltaPos.pitch = 0;
    suctionPos.deltaPos.yaw = 0;
    suctionPos.deltaPos.roll = 0;
#else
    armCtrl[1].delta_angle = dx_axis;
    armCtrl[2].delta_angle = -dy_axis;
    armCtrl[3].delta_angle = dz_axis;
    armCtrl[4].delta_angle = 0;
    armCtrl[5].delta_angle = 0;
    armCtrl[6].delta_angle = 0;
#endif
}

// 朝向控制
void get_orientation_control(fp32 yaw, fp32 pit, fp32 roll)
{
#ifdef ARM_WITH_NUC
    suctionPos.deltaPos.pitch = pit;
    suctionPos.deltaPos.yaw = yaw;
    suctionPos.deltaPos.roll = roll;
    suctionPos.deltaPos.x = 0;
    suctionPos.deltaPos.y = 0;
    suctionPos.deltaPos.z = 0;
#else
    armCtrl[1].delta_angle = 0;
    armCtrl[2].delta_angle = 0;
    armCtrl[3].delta_angle = 0;
    armCtrl[4].delta_angle = pit;
    armCtrl[5].delta_angle = yaw;
    armCtrl[6].delta_angle = roll;
#endif
}

void get_storage(void)
{
    static uint8_t init = 0, align = 0, goal = 0, wait = 0;
    static fp32 set_store_angle[2][6] = {{0.1, -1.68, 1.265, -0.316, -0.116, 0.043}, {0.138, -0.256, 2.65, 1.29, -0.18, -0.076}}; // 设定角度待调试
    static int16_t hingeSetPos[2] = {11, 12};
    armMode = STORE_TEM;
    // 初始化抬升
    if (!init)
    {
        hingeCtrl.wantedSpeed = HINGE_ARM_SPD_MAX_RC;
#ifndef ARM_WITH_NUC
        armCtrl[1].delta_angle = -armCtrl[1].angle;
        armCtrl[2].delta_angle = -armCtrl[2].angle;
        armCtrl[3].delta_angle = -armCtrl[3].angle;
#else
        armCtrl[1].wantedAngle = 0;
        armCtrl[2].wantedAngle = 0;
        armCtrl[3].wantedAngle = 0;
#endif
        hingeCtrl.isInit = 0;
        init = 1;
    }
    if (!goal && hingeCtrl.isInit)
    {
        goal = 1;
        for (uint8_t i = 1; i <= 6; i++)
        {
            armCtrl[i].delta_angle = set_store_angle[rc_p->rc.ch[SWITCH_SD] - 1][i - 1] - armCtrl[i].angle;
            armCtrl[i].wantedAngle = set_store_angle[rc_p->rc.ch[SWITCH_SD] - 1][i - 1];
            goal &= (fabs(armCtrl[i].delta_angle) < 0.001);
        }
        goal &= hingeCtrl.isInit;
    }
    else if (goal)
    {
        if (abs(hingeSetPos[rc_p->rc.ch[SWITCH_SD] - 1] - hingeCtrl.revolutions) < 1)
        {
            hingeCtrl.wantedSpeed = 0;
            align = 1;
        }
        else
        {
            align = 0;
            hingeCtrl.wantedSpeed = (hingeSetPos[rc_p->rc.ch[SWITCH_SD] - 1] - hingeCtrl.revolutions) > 0 ? -HINGE_ARM_SPD_MAX_RC : HINGE_ARM_SPD_MAX_RC;
        }
        if (align)
        {
            if (switch_is_mid(rc_p->rc.ch[AIR_PUMP]))
            {
                laser_off();
                isPumpOn = 0;
            }
            else if (switch_is_down(rc_p->rc.ch[AIR_PUMP]))
            {
                laser_on();
                isPumpOn = 1;
#ifndef ARM_WITH_NUC
                armCtrl[2].delta_angle = -0.01;
#else
                armCtrl[2].wantedAngle = armCtrl[2].angle - 0.01;
#endif
            }
            wait++;
            // 放完后回正
            if (wait > 200)
            {
                for (uint8_t i = 1; i <= 6; i++)
                    armCtrl[i].wantedAngle = 0;
                hingeCtrl.wantedSpeed = HINGE_ARM_SPD_MAX_RC;
                hingeCtrl.isInit = 0;
                armMode = STORE;
                init = 0;
                align = 0;
                goal = 0;
                wait = 0;
            }
        }
    }
}

/// @brief 键鼠自动放矿，测试用
/// @param
void get_storage_keyboard(uint8_t minePOS, uint8_t mineMODE)
{
    static uint8_t init = 0, align = 0, goal = 0, wait = 0;
    static fp32 set_store_angle[2][6] = {{0.1, -1.68, 1.265, -0.316, -0.116, 0.043}, {0.138, -0.256, 2.65, 1.29, -0.18, -0.076}}; // 设定角度待调试
    static int16_t hingeSetPos[2] = {11, 12};
    // 初始化抬升
    if (!init)
    {
        hingeCtrl.wantedSpeed = HINGE_ARM_SPD_MAX_RC;
#ifndef ARM_WITH_NUC
        armCtrl[1].delta_angle = -armCtrl[1].angle;
        armCtrl[2].delta_angle = -armCtrl[2].angle;
        armCtrl[3].delta_angle = -armCtrl[3].angle;
#else
        armCtrl[1].wantedAngle = 0;
        armCtrl[2].wantedAngle = 0;
        armCtrl[3].wantedAngle = 0;
#endif
        hingeCtrl.isInit = 0;
        init = 1;
    }
    if (!goal && hingeCtrl.isInit)
    {
        goal = 1;
        for (uint8_t i = 1; i <= 6; i++)
        {
            armCtrl[i].delta_angle = set_store_angle[minePOS][i - 1] - armCtrl[i].angle;
            armCtrl[i].wantedAngle = set_store_angle[minePOS][i - 1];
            goal &= (fabs(armCtrl[i].delta_angle) < 0.001);
        }
        goal &= hingeCtrl.isInit;
    }
    else if (goal)
    {
        if (abs(hingeSetPos[minePOS] - hingeCtrl.revolutions) < 1)
        {
            hingeCtrl.wantedSpeed = 0;
            align = 1;
        }
        else
        {
            align = 0;
            hingeCtrl.wantedSpeed = (hingeSetPos[minePOS] - hingeCtrl.revolutions) > 0 ? -HINGE_ARM_SPD_MAX_RC : HINGE_ARM_SPD_MAX_RC;
        }
        if (align)
        {
            if (mineMODE)
            {
                laser_off();
                isPumpOn = 0;
            }
            else
            {
                laser_on();
                isPumpOn = 1;
#ifndef ARM_WITH_NUC
                armCtrl[2].delta_angle = -0.01;
#else
                armCtrl[2].wantedAngle = armCtrl[2].angle - 0.01;
#endif
            }
            wait++;
            // 放完后回正
            if (wait > 200)
            {
                for (uint8_t i = 1; i <= 6; i++)
                    armCtrl[i].wantedAngle = 0;
                hingeCtrl.wantedSpeed = HINGE_ARM_SPD_MAX_RC;
                hingeCtrl.isInit = 0;
                armMode = STORE;
                init = 0;
                align = 0;
                goal = 0;
                wait = 0;
            }
        }
    }
}

/// @brief 获取机械臂控制信号
void get_arm_control_sig(void)
{
    static int16_t left_LR_channel = 0, left_BF_channel = 0, right_BF_channel = 0, right_LR_channel = 0;
    static uint16_t shiftPressTime = 0;
    static uint16_t WPressTime = 0;
    static uint8_t pumpPress = 0;
    static uint8_t lastPumpMode = 0;
    static uint8_t minePOS = 3;            // 初始化为无效值
    static uint8_t mineMODE = 3;           // 初始化为无效值
    static uint8_t armCtrlKeyDir[6] = {0}; // 用于键鼠的方向模式控制
    static uint8_t armCtrlKeyOri[6] = {0}; // 用于键鼠的朝向模式控制
    static uint8_t hingeCtrlKey[2] = {0};  // 用于键鼠的机械臂铰链控制
    hingeCtrl.zeroCurrentMark = 0;
    if (*robotMode == ROBOT_STATE_POWERLESS || controller != 1)
    {
        for (uint8_t i = 1; i <= 6; i++)
        {
            armCtrl[i].wantedAngle = armCtrl[i].angle;
            armCtrl[i].zeroVoltMark = 1;
        }
        suctionPos.wantedPos = suctionPos.nowPos;
        hingeCtrl.zeroCurrentMark = 1;
        laser_off();
        isPumpOn = 0;
    }
    if (key_has_changed())
    {
        // 模式选择，键鼠控制时需首先选择
        if (remoteControl_p->keyboard_value & MINER_ARM_DIR_MODE)
        {
            armMode = DIRECTION;
            chassisOrArm = 1;
            for (uint8_t i = 1; i <= 6; i++)
                armCtrl[i].zeroVoltMark = 0;
        }
        if (remoteControl_p->keyboard_value & MINER_ARM_ORI_MODE)
        {
            armMode = ORIENTATION;
            chassisOrArm = 1;
            for (uint8_t i = 1; i <= 6; i++)
                armCtrl[i].zeroVoltMark = 0;
        }
        /*if (remoteControl_p->keyboard_value & MINER_ARM_HINGE_MODE) {
            armMode = HINGE;
            chassisOrArm = 1;
            hingeCtrl.zeroCurrentMark = 0;
        }*/
        if (armMode != STORE && remoteControl_p->keyboard_value & MINER_ARM_STO_MODE)
        {
            armMode = STORE_TEM;
            chassisOrArm = 1;
            mineMODE = 1;
            for (uint8_t i = 1; i <= 6; i++)
                armCtrl[i].zeroVoltMark = 0;
        }
        if (armMode != STORE && remoteControl_p->keyboard_value & MINER_ARM_FET_MODE)
        {
            armMode = STORE_TEM;
            chassisOrArm = 1;
            mineMODE = 0;
            for (uint8_t i = 1; i <= 6; i++)
                armCtrl[i].zeroVoltMark = 0;
        }
        if (remoteControl_p->keyboard_value & CHASSIS_OR_ARM)
        {
            armMode = ARM_NULL;
            chassisOrArm = 0;
        }
        if (armMode == STORE_TEM)
        {
            if (remoteControl_p->keyboard_value & MINER_STO_MODE_1)
                minePOS = 0;
            if (remoteControl_p->keyboard_value & MINER_STO_MODE_2)
                minePOS = 1;
        }
        if (remoteControl_p->keyboard_value & MINER_ARM_LASER)
        {
            if (shiftPressTime < PRESS_LONG_TIME)
            {
                shiftPressTime += LASER_CTRL_TIME;
                pumpPress = 0;
            }
            else // 已经按了足够长的时间了，可以不用再增加了，
            {
                if (!pumpPress)
                {
                    if (isPumpOn)
                    {
                        laser_off();
                        isPumpOn = 0;
                    }
                    else
                    {
                        laser_on();
                        isPumpOn = 1;
                    }
                }
                pumpPress = 1;
            }
        }
        else
            shiftPressTime = 0;
        // if (armMode != FETCH && remoteControl_p->keyboard_value & MINER_ARM_FET_MODE) {
        //     armMode = FETCH;
        //     for (uint8_t i = 1; i <= 6; i++)
        //         armCtrl[i].zeroVoltMark = 0;
        // }

        if (armMode == DIRECTION)
        {

            armCtrlKeyDir[0] = remoteControl_p->keyboard_value & MINER_ARM_X_FORTH;
            armCtrlKeyDir[1] = remoteControl_p->keyboard_value & MINER_ARM_X_BACK;
            armCtrlKeyDir[2] = remoteControl_p->keyboard_value & MINER_ARM_Y_LEFT;
            armCtrlKeyDir[3] = remoteControl_p->keyboard_value & MINER_ARM_Y_RIGHT;
            armCtrlKeyDir[4] = remoteControl_p->keyboard_value & MINER_ARM_Z_UP;
            armCtrlKeyDir[5] = remoteControl_p->keyboard_value & MINER_ARM_Z_DOWN;
            get_direction_control((armCtrlKeyDir[0] - armCtrlKeyDir[1]) * TRANSLATION_DELTA_MAX_KEY, (armCtrlKeyDir[2] - armCtrlKeyDir[3]) * TRANSLATION_DELTA_MAX_KEY, (armCtrlKeyDir[4] - armCtrlKeyDir[5]) * TRANSLATION_DELTA_MAX_KEY);
        }
        if (armMode == ORIENTATION)
        {
            armCtrlKeyOri[0] = remoteControl_p->keyboard_value & MINER_ARM_PITCH_UP;
            armCtrlKeyOri[1] = remoteControl_p->keyboard_value & MINER_ARM_PITCH_DOWN;
            armCtrlKeyOri[2] = remoteControl_p->keyboard_value & MINER_ARM_YAW_LEFT;
            armCtrlKeyOri[3] = remoteControl_p->keyboard_value & MINER_ARM_YAW_RIGHT;
            armCtrlKeyOri[4] = remoteControl_p->keyboard_value & MINER_ARM_ROLL_POS;
            armCtrlKeyOri[5] = remoteControl_p->keyboard_value & MINER_ARM_ROLL_NEG;
            get_orientation_control((armCtrlKeyOri[0] - armCtrlKeyOri[1]) * ORIENTATION_DELTA_MAX_KEY, (armCtrlKeyOri[2] - armCtrlKeyOri[3]) * ORIENTATION_DELTA_MAX_KEY, (armCtrlKeyOri[4] - armCtrlKeyOri[5]) * ORIENTATION_DELTA_MAX_KEY);
        }
        if (chassisOrArm && hingeCtrl.isInit)
        {
            hingeCtrlKey[0] = remoteControl_p->keyboard_value & HINGE_UP;
            hingeCtrlKey[1] = remoteControl_p->keyboard_value & HINGE_DOWN;
            if (hingeCtrlKey[0] - hingeCtrlKey[1])
                hingeCtrl.zeroCurrentMark = 0;
            hingeCtrl.wantedSpeed = (hingeCtrlKey[0] - hingeCtrlKey[1]) * HINGE_ARM_DELTA_MAX_KEY;
        }
        if (armMode == STORE_TEM)
        {
            if (minePOS == 3 || mineMODE == 3)
            {
                // 不做动作
            }
            else
            {
                get_storage_keyboard(minePOS, mineMODE);
            }
        }
        if (armMode == STORE)
        {
            minePOS = 3;
            mineMODE = 3;
        }
        // if(armMode == FETCH){
        //     get_fetch();
        // }
#ifndef ARM_WITH_NUC
        if (armMode != STORE && armMode != FETCH)
        {
            limit_angle(armCtrl[1].angle + armCtrl[1].delta_angle, armCtrl[1].wantedAngle, MOTOR_1_MIN_LIMIT_ANGLE, MOTOR_1_MAX_LIMIT_ANGLE);
            limit_angle(armCtrl[2].angle + armCtrl[2].delta_angle, armCtrl[2].wantedAngle, MOTOR_2_MIN_LIMIT_ANGLE, MOTOR_2_MAX_LIMIT_ANGLE);
            limit_angle(armCtrl[3].angle + armCtrl[3].delta_angle, armCtrl[3].wantedAngle, MOTOR_3_MIN_LIMIT_ANGLE, MOTOR_3_MAX_LIMIT_ANGLE);
            limit_angle(armCtrl[4].angle + armCtrl[4].delta_angle, armCtrl[4].wantedAngle, MOTOR_4_MIN_LIMIT_ANGLE, MOTOR_4_MAX_LIMIT_ANGLE);
            limit_angle(armCtrl[5].angle + armCtrl[5].delta_angle, armCtrl[5].wantedAngle, MOTOR_5_MIN_LIMIT_ANGLE, MOTOR_5_MAX_LIMIT_ANGLE);
            limit_angle(armCtrl[6].angle + armCtrl[6].delta_angle, armCtrl[6].wantedAngle, MOTOR_6_MIN_LIMIT_ANGLE, MOTOR_6_MAX_LIMIT_ANGLE);
            // armCtrl[i].wantedAngle = armCtrl[i].angle + armCtrl[i].delta_angle;
            // armCtrl[i].wantedAngle = kalmanFilter(&kfpArmWantAgl[i], armCtrl[i].wantedAngle);
        }
#endif
    }
    else
    {
        if (switch_is_down(rc_p->rc.ch[RC_CHASSIS_OR_ARM]))
        {
            rc_deadband_limit(rc_p->rc.ch[HANDLE_LEFT_LR], left_LR_channel, GIMBAL_RC_DEADLINE);
            rc_deadband_limit(rc_p->rc.ch[HANDLE_LEFT_BF], left_BF_channel, GIMBAL_RC_DEADLINE);
            rc_deadband_limit(rc_p->rc.ch[HANDLE_RIGHT_BF], right_BF_channel, GIMBAL_RC_DEADLINE);
            rc_deadband_limit(rc_p->rc.ch[HANDLE_RIGHT_LR], right_LR_channel, GIMBAL_RC_DEADLINE);
            for (uint8_t i = 1; i <= 6; i++)
                armCtrl[i].zeroVoltMark = 0;
            if (switch_is_up(rc_p->rc.ch[RC_ARM_MODE]))
            {
                armMode = DIRECTION;
                get_direction_control(left_BF_channel * TRANSLATION_RC_SEN, left_LR_channel * TRANSLATION_RC_SEN, right_BF_channel * TRANSLATION_RC_SEN);
            }
            else if (switch_is_mid(rc_p->rc.ch[RC_ARM_MODE]))
            {
                armMode = ORIENTATION;
                get_orientation_control(left_LR_channel * ORIENTATION_RC_SEN, left_BF_channel * ORIENTATION_RC_SEN, right_LR_channel * ORIENTATION_RC_SEN);
                if (hingeCtrl.isInit)
                {
                    hingeCtrl.zeroCurrentMark = 0;
                    hingeCtrl.wantedSpeed = -right_BF_channel * HINGE_ARM_RC_SEN;
                }
            }
            else if (switch_is_down(rc_p->rc.ch[RC_ARM_MODE]))
            {
                if (armMode != STORE)
                    get_storage();
            }
#ifndef ARM_WITH_NUC
            if (armMode != STORE && armMode != FETCH)
            {
                limit_angle(armCtrl[1].angle + armCtrl[1].delta_angle, armCtrl[1].wantedAngle, MOTOR_1_MIN_LIMIT_ANGLE, MOTOR_1_MAX_LIMIT_ANGLE);
                limit_angle(armCtrl[2].angle + armCtrl[2].delta_angle, armCtrl[2].wantedAngle, MOTOR_2_MIN_LIMIT_ANGLE, MOTOR_2_MAX_LIMIT_ANGLE);
                limit_angle(armCtrl[3].angle + armCtrl[3].delta_angle, armCtrl[3].wantedAngle, MOTOR_3_MIN_LIMIT_ANGLE, MOTOR_3_MAX_LIMIT_ANGLE);
                limit_angle(armCtrl[4].angle + armCtrl[4].delta_angle, armCtrl[4].wantedAngle, MOTOR_4_MIN_LIMIT_ANGLE, MOTOR_4_MAX_LIMIT_ANGLE);
                limit_angle(armCtrl[5].angle + armCtrl[5].delta_angle, armCtrl[5].wantedAngle, MOTOR_5_MIN_LIMIT_ANGLE, MOTOR_5_MAX_LIMIT_ANGLE);
                limit_angle(armCtrl[6].angle + armCtrl[6].delta_angle, armCtrl[6].wantedAngle, MOTOR_6_MIN_LIMIT_ANGLE, MOTOR_6_MAX_LIMIT_ANGLE);
                // armCtrl[i].wantedAngle = armCtrl[i].angle + armCtrl[i].delta_angle;
                // armCtrl[i].wantedAngle = kalmanFilter(&kfpArmWantAgl[i], armCtrl[i].wantedAngle);
            }
#endif
        }
        else if ((switch_is_up(rc_p->rc.ch[RC_CHASSIS_OR_ARM])) && (switch_is_down(rc_p->rc.ch[RC_ARM_MODE])) && hingeCtrl.isInit)
        {
            hingeCtrl.zeroCurrentMark = 0;
            rc_deadband_limit(rc_p->rc.ch[HANDLE_RIGHT_BF], right_BF_channel, GIMBAL_RC_DEADLINE);
            hingeCtrl.wantedSpeed = -right_BF_channel * HINGE_ARM_RC_SEN;
        }
        if (*robotMode != ROBOT_STATE_POWERLESS)
        {
            if (switch_is_up(rc_p->rc.ch[AIR_PUMP]) && lastPumpMode == 0)
            {
                lastPumpMode = 1;
                if (isPumpOn == 0)
                {
                    isPumpOn = 1;
                    laser_on();
                }
                else
                {
                    isPumpOn = 0;
                    laser_off();
                }
            }
            else if (!switch_is_up(rc_p->rc.ch[AIR_PUMP]))
                lastPumpMode = 0;
        }
    }
}

// 末端关节旋转测试
void cal_suction_pos(struct armMotorCtrl_t armctrl[])
{
    float q[7] = {0, 0, 0, 0, 0, 0, 0};
    q[0] = 0;
    q[1] = armctrl[1].angle;
    q[2] = armctrl[2].angle;
    q[3] = armctrl[3].angle;
    q[4] = armctrl[4].angle;
    q[5] = armctrl[5].angle;
    q[6] = armctrl[6].angle;
    // Pose pose = fkine(q);
    suctionPos.nowPos = fkine(q);
    // print_pose("Wrist Rotation (90 deg)", pose);
}

Pose fkine(float value[7])
{
    // 关节参数计算
    Matrix4x4 T[7];

    // 关节0: Prismatic (d = value[0])
    T[0] = joint_transform(0, value[0], 0, -M_PI_2);

    // 关节1: Revolute (theta = value[1])
    T[1] = joint_transform(value[1], 0, 0, -M_PI_2);

    // 关节2: Revolute (theta = value[2])
    T[2] = joint_transform(value[2], 0, 325.9, M_PI);

    // 关节3: Revolute (theta = value[3])
    T[3] = joint_transform(value[3], 59.6, 239.78, M_PI);

    // 关节4: Revolute (theta = value[4] + pi/2)
    T[4] = joint_transform(value[4] + M_PI_2, 59.53, 0, M_PI_2);

    // 关节5: Revolute (theta = value[5] + pi/2)
    T[5] = joint_transform(value[5] - M_PI_2, 66.14, 0, M_PI_2);

    // 关节6: Revolute (theta = value[6])
    T[6] = joint_transform(value[6], 104.5, 0, 0);

    // 计算总变换矩阵
    Matrix4x4 T_total = T[0];
    for (int i = 1; i < 7; i++)
    {
        T_total = matrix_mult(T_total, T[i]);
    }

    // 提取位置
    Pose pose;
    pose.x = T_total.data[0][3];
    pose.y = T_total.data[1][3];
    pose.z = T_total.data[2][3];

    // 提取欧拉角 (Z-Y-X顺序，yaw-pitch-roll)
    float r31 = T_total.data[2][0];
    float r11 = T_total.data[0][0];
    float r21 = T_total.data[1][0];
    float r32 = T_total.data[2][1];
    float r33 = T_total.data[2][2];

    pose.pitch = asinf(-r31);
    float cp = cosf(pose.pitch);

    if (fabsf(cp) > 1e-6)
    {
        pose.roll = atan2f(r32 / cp, r33 / cp);
        pose.yaw = atan2f(r21 / cp, r11 / cp);
    }
    else
    {
        // 万向锁处理
        pose.roll = 0;
        pose.yaw = atan2f(-T_total.data[0][1], T_total.data[1][1]);
    }

    return pose;
}

Matrix4x4 matrix_mult(Matrix4x4 a, Matrix4x4 b)
{
    Matrix4x4 result;
    for (int i = 0; i < 4; i++)
    {
        for (int j = 0; j < 4; j++)
        {
            result.data[i][j] = 0;
            for (int k = 0; k < 4; k++)
            {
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
void arm_task(void const *pvParameters)
{
    osDelay(ARM_TASK_INIT_TIME); // 等待初始化
    init_arm_ctrls();
    robotMode = get_robot_present_mode(); // 获取机器人模式指针
    rc_p = get_remote_control_point();    // 获取遥控器数据和NUC数据指针
    // 获取NUC数据指针
    nuc_p_1 = get_arm_serial_down_message_point_1();
    nuc_p_4 = get_arm_serial_down_message_point_4();
    remoteControl_p = get_usart_remote_control_p();
    custom_robot_p = get_custom_robot_P();
    while (1)
    {
        CAN_cmd_betweentwoSTM1(*robotMode, rc_p->rc.ch[RC_CHASSIS_OR_ARM], rc_p->rc.ch[RC_ARM_MODE], remoteControl_p->keyboard_value, chassisOrArm, key_has_changed());
        CAN_cmd_betweentwoSTM2(rc_p->rc.ch[0], rc_p->rc.ch[1], rc_p->rc.ch[2], rc_p->rc.ch[3]);
        CAN_cmd_betweentwoSTM3(remoteControl_p->mouse_x, remoteControl_p->mouse_y);
        refresh_motor_angle();

        if (HAL_GetTick() - last_motor_enable_time >= 200){
            motor_reenable();          // 执行电机使能逻辑
            last_motor_enable_time = HAL_GetTick(); // 更新上次执行时间
        }; // 电机失能重新使能

#ifdef ARM_WITH_NUC
        cal_suction_pos(armCtrl);
#endif
        get_arm_control_sig();
#ifdef ARM_WITH_NUC
        if (armMode != STORE_TEM)
            calc_motor_angle(armCtrl, suctionPos.wantedPos);
#endif
        testangle1 = suctionPos.nowPos.x;
        testangle2 = suctionPos.nowPos.y;
        testangle3 = suctionPos.nowPos.z;
        testangle4 = suctionPos.nowPos.roll;
        testangle5 = suctionPos.nowPos.pitch;
        testangle6 = suctionPos.nowPos.yaw;
        Testangle1 = armCtrl[1].angle;
        Testangle2 = armCtrl[2].angle;
        Testangle3 = armCtrl[3].angle;
        Testangle4 = armCtrl[4].angle;
        Testangle5 = armCtrl[5].angle;
        Testangle6 = armCtrl[6].angle;
        calc_give_volt();
        update_mit_integral();
        CAN_cmd_all(0);
        CAN_cmd_arm_lifting(hingeCtrl.zeroCurrentMark ? 0 : hingeCtrl.giveVolt);
        if (!hingeCtrl.isInit)
            whether_hinge_stop();
        osDelay(ARM_TASK_CTRL_TIME); // 阻塞线程
    }
}
#endif