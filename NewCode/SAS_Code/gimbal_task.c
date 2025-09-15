#include "gimbal_task.h"

int testangle=0;

struct gimbalMotorCtrl_t
{
    // rads
    const fp32 *anglePoint;   // 从姿态解算任务得到的角度位置
    const fp32 *gyroPointer;  // 陀螺仪角速度指针
    fp32 nowAbsoluteAngle;    // 当前姿态角
    fp32 radSpeed;            // 角速度 rad/s
    fp32 wantedAbsoluteAngle; // 目标姿态角

    // PIDs
    pid_type_def spdPid; // 用于控制速度的PID环。输入角速度 rad/s, 输出GM6020电压 int16
    pid_type_def aglPid; // 用于控制角度的PID环。输入角度 rad,输出角速度rad/s

    // 控制量
    int16_t giveVolt; // GM6020发送电压
    uint8_t zeroVoltMark;
};


static struct gimbalMotorCtrl_t gimbalPitchCtrl, gimbalYawCtrl;
static struct gimbalMotorCtrl_t *gimbalCtrl[2] = {&gimbalPitchCtrl, &gimbalYawCtrl};
static  hingeMotorCtrl_t hingeCtrl;
uint8_t init; // 铰链初始化下降

#ifndef MINER_ARM
static fp32 yawSpdPID[3] = {YAW_SPD_KP, YAW_SPD_KI, YAW_SPD_KD};
static fp32 pitchSpdPID[3] = {PITCH_SPD_KP, PITCH_SPD_KI, PITCH_SPD_KD};
static fp32 yawAglPID[3] = {YAW_AGL_KP, YAW_AGL_KI, YAW_AGL_KD};
static fp32 pitchAglPID[3] = {PITCH_AGL_KP, PITCH_AGL_KI, PITCH_AGL_KD};

static fp32 hingePID[3] = {M3508_HINGE_MOTOR_SPEED_PID_KP, M3508_HINGE_MOTOR_SPEED_PID_KI, M3508_HINGE_MOTOR_SPEED_PID_KD};
#endif

#ifdef MINER
static betweenTwoSTM_t* betweenTwoSTMMessage_p;
#endif

static const uint8_t *robotMode;
// 控制指针
#ifndef MINER
static const RC_ctrl_t *rc_p;  // 遥控器位置指针，需要初始化
#endif
// static const fromNUC_t *nuc_p; // NUC数据位置。未来制造全自动机器人时需要
static const NUC_can_cmd_decoded_t * nuc_p;   // NUC数据解码指针
static const remote_control_t* remoteControl_p; //图传链路控制

#ifndef MINER
const int16_t *triggerCurrent_p;
#endif

typedef struct
{
    fp32 LastP; // 上次估算协方差 初始化值为0.02
    fp32 Now_P; // 当前估算协方差 初始化值为0
    fp32 out;   // 卡尔曼滤波器输出 初始化值为0
    fp32 Kg;    // 卡尔曼增益 初始化值为0
    fp32 Q;     // 过程噪声协方差 初始化值为0.00001
    fp32 R;     // 观测噪声协方差 初始化值为0.00003
} KFP_t;        // Kalman Filter parameter

KFP_t KfpPitchWantAgl = {0.02, 0, 0, 0.9, 0.0001, 0.0003};
KFP_t KfpYawWantAgl = {0.02, 0, 0, 0.9, 0.0001, 0.0003};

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

static void init_gimbal_ctrls(void)
{
    uint8_t i;
    // 初始化绝对角度位置
    #ifdef MINER_GIMBAL_CHASSIS
        gimbalYawCtrl.anglePoint = (&(get_DM_motor_measure_point(14)->para.pos));
        gimbalPitchCtrl.anglePoint = (&(get_DM_motor_measure_point(13)->para.pos));
        for (uint8_t j = 0; j < 5; j++)
            for (uint8_t k = 1; k <=2; k++) {
                CAN_cmd_camera_motor_enable(k);
                osDelay(100);
            }
        hingeCtrl.wantedSpeed = 0;
        hingeCtrl.zeroCurrentMark = 0;
        hingeCtrl.isInit = 0;
        init = 0;
    #else
        gimbalYawCtrl.anglePoint = get_INS_angle_point();           // 第一个角度
        #ifdef INFANTRY
        gimbalPitchCtrl.anglePoint = (&(get_INS_angle_point()[2])); // 第三个角度
        #else
        gimbalPitchCtrl.anglePoint = (&(get_INS_angle_point()[1]));
        #endif

        gimbalYawCtrl.gyroPointer = &(get_gyro_data_point()[2]);
        
        #ifdef INFANTRY
        gimbalPitchCtrl.gyroPointer = &(get_gyro_data_point()[0]);
        #else
        gimbalPitchCtrl.gyroPointer = &(get_gyro_data_point()[1]);
        #endif
    #endif

#ifndef MINER_ARM
    // 初始化PID参数
    // 两个双环PID不共用参数
    PID_init(&(gimbalPitchCtrl.spdPid), PID_POSITION, pitchSpdPID, PITCH_VOLT_MAX_OUT, PITCH_VOLT_MAX_IOUT);
    PID_init(&(gimbalYawCtrl.spdPid), PID_POSITION, yawSpdPID, YAW_VOLT_MAX_OUT, YAW_VOLT_MAX_IOUT);

    PID_init(&(gimbalPitchCtrl.aglPid), PID_POSITION, pitchAglPID, PITCH_AGL_SPD_MAX_OUT, PITCH_AGL_SPD_MAX_IOUT);
    PID_init(&(gimbalYawCtrl.aglPid), PID_POSITION, yawAglPID, YAW_AGL_SPD_MAX_OUT, YAW_AGL_SPD_MAX_IOUT);

    PID_init(&(hingeCtrl.spdPID), PID_POSITION, hingePID, HINGE_VOLT_MAX_OUT, HINGE_VOLT_MAX_IOUT);
#endif

    // 初始化当前角度和目标角度、pid参数、里程碑栈法数据
    for (i = 0; i < 2; i++)
    {
        (gimbalCtrl[i])->zeroVoltMark = 0;
        (gimbalCtrl[i])->nowAbsoluteAngle = *((gimbalCtrl[i])->anglePoint);
        #ifdef MINER_GIMBAL_CHASSIS
            gimbalCtrl[i]->wantedAbsoluteAngle = 0;
        #else
            gimbalCtrl[i]->wantedAbsoluteAngle = (gimbalCtrl[i])->nowAbsoluteAngle;
        #endif
    }
    PID_clear(&gimbalYawCtrl.aglPid);
    PID_clear(&gimbalYawCtrl.spdPid);
    PID_clear(&gimbalPitchCtrl.aglPid);
    PID_clear(&gimbalPitchCtrl.spdPid);
    PID_clear(&(hingeCtrl.spdPID));
    gimbalYawCtrl.radSpeed = 0;
    gimbalPitchCtrl.radSpeed = 0;
}

fp32 radFormat(fp32 rawAngle)
{
    while (rawAngle > PI)
        rawAngle -= (2 * PI);
    while (rawAngle < (-PI))
        rawAngle += (2 * PI);
    return rawAngle;
}

fp32 gimbal_PID_calc(pid_type_def *pid, fp32 ref, fp32 set)
{
    if (pid == NULL)
    {
        return 0.0f;
    }

    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    pid->set = set;
    pid->fdb = ref;
    pid->error[0] = radFormat(set - ref);
    if (pid->mode == PID_POSITION)
    {
        pid->Pout = pid->Kp * pid->error[0];
        pid->Iout += pid->Ki * pid->error[0];
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        pid->Dbuf[0] = (pid->error[0] - pid->error[1]);
        pid->Dout = pid->Kd * pid->Dbuf[0];
        range_limit_inside(pid->Iout, pid->max_iout);
        pid->out = pid->Pout + pid->Iout + pid->Dout;
        range_limit_inside(pid->out, pid->max_out);
    }
    else if (pid->mode == PID_DELTA)
    {
        pid->Pout = pid->Kp * (pid->error[0] - pid->error[1]);
        pid->Iout = pid->Ki * pid->error[0];
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        pid->Dbuf[0] = (pid->error[0] - 2.0f * pid->error[1] + pid->error[2]);
        pid->Dout = pid->Kd * pid->Dbuf[0];
        pid->out += pid->Pout + pid->Iout + pid->Dout;
        range_limit_inside(pid->out, pid->max_out);
    }
    return pid->out;
}

void refresh_angle_states(void)
{
    // 当前姿态角和角速度
    gimbalYawCtrl.nowAbsoluteAngle = *(gimbalYawCtrl.anglePoint);
    gimbalYawCtrl.radSpeed = *(gimbalYawCtrl.gyroPointer);
#ifdef INFANTRY
        gimbalPitchCtrl.nowAbsoluteAngle = *(gimbalPitchCtrl.anglePoint);
        gimbalPitchCtrl.radSpeed = *(gimbalPitchCtrl.gyroPointer);
#else
    #ifdef MINER_GIMBAL_CHASSIS
        gimbalPitchCtrl.nowAbsoluteAngle = *(gimbalPitchCtrl.anglePoint);
        gimbalPitchCtrl.radSpeed = *(gimbalPitchCtrl.gyroPointer);
    #else
        gimbalPitchCtrl.nowAbsoluteAngle =-*(gimbalPitchCtrl.anglePoint);
        gimbalPitchCtrl.radSpeed =-*(gimbalPitchCtrl.gyroPointer);
    #endif
#endif

#ifdef MINER_GIMBAL_CHASSIS
    static int8_t rotate = 0;
    hingeCtrl.ecd = get_motor_measure_point(GIMBAL_CAMERA_LIFTING_M)->ecd;
    hingeCtrl.nowSpeed = get_motor_measure_point(GIMBAL_CAMERA_LIFTING_M)->speed_rpm;
    if (rotate == 0 && hingeCtrl.ecd > HINGE_ECD_EDGE)
        rotate = 1;
    else if (rotate && hingeCtrl.ecd < HINGE_ECD_EDGE) {
        rotate = 0;
        if (hingeCtrl.nowSpeed < 0)
            hingeCtrl.revolutions++;
        else if (hingeCtrl.nowSpeed > 0)
            hingeCtrl.revolutions--;
    }
#endif
}

#ifdef STM_STUDIO_PITCH_CHANNEL
int16_t stm_pitch_channel;
#endif

#ifdef SENTRY
void set_auto_scan_pitch_yaw() {
    // nothing happens
    // auto scan mode
    // sin function
    // max = 0.0
    // min = PITCH_TEST_RAD_MIN
    // period = 2s
    // gimbalYawCtrl.wantedAbsoluteAngle = gimbalYawCtrl.nowAbsoluteAngle + GIMBAL_AUTO_SPIN_SPEED * GIMBAL_TASK_CTRL_TIME / 1000.0;
    gimbalPitchCtrl.wantedAbsoluteAngle = (0.0 + PITCH_TEST_RAD_MIN) / 2 + (0.0 - PITCH_TEST_RAD_MIN) * sin((HAL_GetTick() % 2000)/2000.0 * 2*PI);
    gimbalYawCtrl.wantedAbsoluteAngle = gimbalYawCtrl.wantedAbsoluteAngle + GIMBAL_AUTO_SPIN_SPEED * GIMBAL_TASK_CTRL_TIME / 1000.0; // 是增加wanted，以避免静差影响
}
#endif

void get_control_angles(void)
{
    static fp32 Manual_selfTargetOffsetPitch = 0, Manual_selfTargetOffsetYaw = 0;
    static int16_t yaw_channel = 0, pitch_channel = 0;
    #ifdef MINER_GIMBAL_CHASSIS

    static uint8_t hingeCtrlKey[2] = {0};
    #endif
    #ifndef MINER
    rc_deadband_limit(rc_p->rc.ch[RC_GIMBAL_YAW], yaw_channel, GIMBAL_RC_DEADLINE);
    rc_deadband_limit(rc_p->rc.ch[RC_GIMBAL_PITCH], pitch_channel, GIMBAL_RC_DEADLINE);
    #else
    betweenTwoSTMMessage_deadband_limit(betweenTwoSTMMessage_p->rc_ch[RC_GIMBAL_YAW], yaw_channel, GIMBAL_RC_DEADLINE);
    betweenTwoSTMMessage_deadband_limit(betweenTwoSTMMessage_p->rc_ch[RC_GIMBAL_PITCH], pitch_channel, GIMBAL_RC_DEADLINE);
    #endif
    #ifdef STM_STUDIO_PITCH_CHANNEL
    stm_pitch_channel=pitch_channel;
    #endif
    static uint8_t lastMode = ROBOT_STATE_POWERLESS; // 初始化为无力
    if (lastMode != (*robotMode))
    {
        gimbalYawCtrl.wantedAbsoluteAngle = gimbalYawCtrl.nowAbsoluteAngle;
    }
    lastMode = *robotMode;
    gimbalYawCtrl.zeroVoltMark = 0;
    gimbalPitchCtrl.zeroVoltMark = 0;
    hingeCtrl.zeroCurrentMark = 0;
    if (*robotMode == ROBOT_STATE_POWERLESS)
    {
        gimbalYawCtrl.zeroVoltMark = 1;
        gimbalPitchCtrl.zeroVoltMark = 1;
        Manual_selfTargetOffsetPitch = 0;
        Manual_selfTargetOffsetYaw = 0;
        gimbalPitchCtrl.wantedAbsoluteAngle = 0;
        gimbalYawCtrl.wantedAbsoluteAngle = 0;
        hingeCtrl.zeroCurrentMark = 1;
    }
#ifdef MINER_GIMBAL_CHASSIS
    else {
        gimbalYawCtrl.wantedAbsoluteAngle += betweenTwoSTMMessage_p->mouseX * YAW_MOUSE_SEN * 0.5;
        gimbalPitchCtrl.wantedAbsoluteAngle += betweenTwoSTMMessage_p->mouseY * PITCH_MOUSE_SEN * 3;
        if (!switch_is_down(betweenTwoSTMMessage_p->switch_A) && switch_is_up(betweenTwoSTMMessage_p->switch_B)) {
            gimbalYawCtrl.wantedAbsoluteAngle += (yaw_channel * YAW_RC_SEN) / 2 ;
            gimbalPitchCtrl.wantedAbsoluteAngle += (pitch_channel * PITCH_RC_SEN) / 2;
        }
        gimbalYawCtrl.wantedAbsoluteAngle = kalmanFilter(&KfpYawWantAgl, gimbalYawCtrl.wantedAbsoluteAngle);
        gimbalPitchCtrl.wantedAbsoluteAngle = kalmanFilter(&KfpPitchWantAgl, gimbalPitchCtrl.wantedAbsoluteAngle);
    }
#endif
#ifndef MINER
    else if (*robotMode == ROBOT_STATE_AUTO) // 全自动模式
    {
        #ifdef SENTRY
            // 哨兵的全自动模式
            if(toe_is_error(MINI_PC_TOE)) {
                set_auto_scan_pitch_yaw();
            } else {
                if (gimbal_NUC_is_available())
                { 
                    #ifdef USE_USART
                    gimbalYawCtrl.wantedAbsoluteAngle = gimbalYawCtrl.nowAbsoluteAngle + nuc_p->yaw;
                    gimbalPitchCtrl.wantedAbsoluteAngle = ((fp32)nuc_p->pitch);
                    #endif
                    #ifdef USE_CAN
                    if(nuc_p->found) {
                        gimbalYawCtrl.wantedAbsoluteAngle = gimbalYawCtrl.nowAbsoluteAngle + ((fp32)nuc_p->yaw);
                        gimbalPitchCtrl.wantedAbsoluteAngle =gimbalPitchCtrl.nowAbsoluteAngle+ ((fp32)nuc_p->pitch);
                    } else {
                        set_auto_scan_pitch_yaw();
                    }
                    #endif
                    gimbal_clear_read_mark();
                }
            }
        #else // 英雄和步兵的全自动模式
            // 哨兵的全自动模式
            if(toe_is_error(MINI_PC_TOE)) {
                // nothing to do
            } else {
                if (gimbal_NUC_is_available())
                {   
                    #ifdef USE_USART
                    gimbalYawCtrl.wantedAbsoluteAngle = gimbalYawCtrl.nowAbsoluteAngle + nuc_p->yaw;
                    gimbalPitchCtrl.wantedAbsoluteAngle = ((fp32)nuc_p->pitch);
                    #endif
                    #ifdef USE_CAN
                    gimbalYawCtrl.wantedAbsoluteAngle = gimbalYawCtrl.nowAbsoluteAngle + ((fp32)nuc_p->yaw);
                    gimbalPitchCtrl.wantedAbsoluteAngle =gimbalPitchCtrl.nowAbsoluteAngle+ ((fp32)nuc_p->pitch);
                    #endif
                    gimbal_clear_read_mark();
                }
            }
        #endif
        
    }
    else
    {
        // 普通车模式。
        if (!robot_is_auxiliaryTarget()) // 非自瞄状态，使用遥控器和鼠标控制云台姿态
        {
            gimbalYawCtrl.wantedAbsoluteAngle += yaw_channel * YAW_RC_SEN + remoteControl_p->mouse_x * PITCH_MOUSE_SEN;
            gimbalPitchCtrl.wantedAbsoluteAngle += pitch_channel * PITCH_RC_SEN + remoteControl_p->mouse_y * PITCH_MOUSE_SEN;
        }
        else
        {
            // 自瞄模式，直接跟随NUC数据。只有英雄和步兵可能是自瞄状态。自瞄状态是普通车或者小陀螺模式下按下鼠标右键开启的云台自动跟随自瞄的方法。
            if (gimbal_NUC_is_available())
            {
                gimbalYawCtrl.wantedAbsoluteAngle = gimbalYawCtrl.nowAbsoluteAngle + ((fp32)nuc_p->yaw);
                gimbalPitchCtrl.wantedAbsoluteAngle =gimbalPitchCtrl.nowAbsoluteAngle+ ((fp32)nuc_p->pitch);
                gimbal_clear_read_mark();
            }
        }
        gimbalYawCtrl.wantedAbsoluteAngle = kalmanFilter(&KfpYawWantAgl, gimbalYawCtrl.wantedAbsoluteAngle);
        gimbalPitchCtrl.wantedAbsoluteAngle = kalmanFilter(&KfpPitchWantAgl, gimbalPitchCtrl.wantedAbsoluteAngle);
    }
#endif
    #ifdef MINER_GIMBAL_CHASSIS
    if (betweenTwoSTMMessage_p->whetherKeyChange) {
        if(!betweenTwoSTMMessage_p->chassisOrArm && (*robotMode != ROBOT_STATE_POWERLESS)) {
            hingeCtrlKey[0] = remoteControl_p->keyboard_value & HINGE_UP;
            hingeCtrlKey[1] = remoteControl_p->keyboard_value & HINGE_DOWN;
            if(hingeCtrlKey[0] - hingeCtrlKey[1])
                hingeCtrl.zeroCurrentMark = 0;
            hingeCtrl.wantedSpeed = (hingeCtrlKey[0] - hingeCtrlKey[1])*HINGE_DELTA_MAX_KEY;
        }
    } else {
        if (*robotMode != ROBOT_STATE_POWERLESS && (switch_is_up(betweenTwoSTMMessage_p->switch_A)) && (switch_is_mid(betweenTwoSTMMessage_p->switch_B))) {
            hingeCtrl.zeroCurrentMark = 0;
            hingeCtrl.wantedSpeed = pitch_channel * HINGE_RC_SEN;
        }
        else {
            hingeCtrl.wantedSpeed = 0;
        }
    }
    #endif
}

void limit_angles()
{
    struct gimbalMotorCtrl_t *c;
    int i;
    for (i = 0; i < 2; i++)
    {
        c = gimbalCtrl[i];
        if (radFormat(c->wantedAbsoluteAngle - c->nowAbsoluteAngle) > (PI / 2))
            c->wantedAbsoluteAngle = c->nowAbsoluteAngle + (PI / 2);
        if (radFormat(c->wantedAbsoluteAngle - c->nowAbsoluteAngle) < (-PI / 2))
            c->wantedAbsoluteAngle = c->nowAbsoluteAngle - (PI / 2);
    }
#ifndef MINER
    if (radFormat(gimbalPitchCtrl.wantedAbsoluteAngle) > PITCH_TEST_RAD_MAX)
        gimbalPitchCtrl.wantedAbsoluteAngle = PITCH_TEST_RAD_MAX;
    if (radFormat(gimbalPitchCtrl.wantedAbsoluteAngle) < PITCH_TEST_RAD_MIN)
        gimbalPitchCtrl.wantedAbsoluteAngle = PITCH_TEST_RAD_MIN;
#endif
#ifdef MINER_GIMBAL_CHASSIS
    if (radFormat(gimbalPitchCtrl.wantedAbsoluteAngle) > PITCH_LIMIT_RAD_MAX)
        gimbalPitchCtrl.wantedAbsoluteAngle = PITCH_LIMIT_RAD_MAX;
    if (radFormat(gimbalPitchCtrl.wantedAbsoluteAngle) < PITCH_LIMIT_RAD_MIN)
        gimbalPitchCtrl.wantedAbsoluteAngle = PITCH_LIMIT_RAD_MIN;
    if (radFormat(gimbalYawCtrl.wantedAbsoluteAngle) > YAW_LIMIT_RAD_MAX)
        gimbalYawCtrl.wantedAbsoluteAngle = YAW_LIMIT_RAD_MAX;
    if (radFormat(gimbalYawCtrl.wantedAbsoluteAngle) < YAW_LIMIT_RAD_MIN)
        gimbalYawCtrl.wantedAbsoluteAngle = YAW_LIMIT_RAD_MIN;
#endif
}


#ifdef STM_STUDIO_PITCH_PID
#define LimitMax(input, max)   \
    {                          \
        if (input > max)       \
        {                      \
            input = max;       \
        }                      \
        else if (input < -max) \
        {                      \
            input = -max;      \
        }                      \
    }

fp32 pidPout,pidIout,pidDout;
fp32 PID_calc_STM_STUDIO_PITCH_PID(pid_type_def *pid, fp32 ref, fp32 set,uint8_t i)
{
    if (pid == NULL)
    {
        return 0.0f;
    }

    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    pid->set = set;
    pid->fdb = ref;
    pid->error[0] = set - ref;
    if (pid->mode == PID_POSITION)
    {
        pid->Pout = pid->Kp * pid->error[0];
        pid->Iout += pid->Ki * pid->error[0];
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        pid->Dbuf[0] = (pid->error[0] - pid->error[1]);
        pid->Dout = pid->Kd * pid->Dbuf[0];
        LimitMax(pid->Iout, pid->max_iout);
        pid->out = pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
    }
    else if (pid->mode == PID_DELTA)
    {
        pid->Pout = pid->Kp * (pid->error[0] - pid->error[1]);
        pid->Iout = pid->Ki * pid->error[0];
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        pid->Dbuf[0] = (pid->error[0] - 2.0f * pid->error[1] + pid->error[2]);
        pid->Dout = pid->Kd * pid->Dbuf[0];
        pid->out += pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
    }
    if(i==0){
        pidPout=pid->Pout;
        pidIout=pid->Iout;
        pidDout=pid->Dout;
    }
    return pid->out;
}
#endif

void calc_PID(void)
{
    uint8_t i;
    struct gimbalMotorCtrl_t *c;
    for (i = 0; i < 2; i++)
    {
        c = gimbalCtrl[i];
        gimbal_PID_calc(&(c->aglPid), c->nowAbsoluteAngle, c->wantedAbsoluteAngle); // 关乎旋转方向的PID控制器
        PID_calc(&(c->spdPid), c->radSpeed, (c->aglPid).out);                       // 普通的速度控制环
        c->giveVolt = c->spdPid.out;                                                // 给电压
        if (c->zeroVoltMark == 1)
        {
            c->giveVolt = 0;
        }
    }
#ifdef MINER_GIMBAL_CHASSIS
    PID_calc(&(hingeCtrl.spdPID), hingeCtrl.nowSpeed, hingeCtrl.wantedSpeed);
    hingeCtrl.giveVolt = hingeCtrl.spdPID.out;
    if (hingeCtrl.zeroCurrentMark == 1)
        hingeCtrl.giveVolt = 0;
#endif
}

#ifdef MINER_GIMBAL_CHASSIS
static void whether_hinge_stop(void)
{
    static uint8_t isSwitch = 0, stop = 0, wait = 0;
    fp32 nowHingeSpeed = 0.0f;
    deadband_limit(hingeCtrl.nowSpeed, nowHingeSpeed, HINGE_MOTOR_SPEED_DEADLINE);
    nowHingeSpeed = fabs(hingeCtrl.nowSpeed);
    wait++;
    if (wait > 20) {
        if (isSwitch == 0 && nowHingeSpeed > HINGE_MOTOR_SPEED_DEADLINE)
            isSwitch = 1;
        else if (isSwitch == 1 && nowHingeSpeed == 0.0f) {
            isSwitch = 0;
            init = 1;
            hingeCtrl.wantedSpeed = 0;
            hingeCtrl.revolutions = 0;
            wait = 0;
        }
        if (nowHingeSpeed < HINGE_MOTOR_SPEED_DEADLINE)
            stop++;
        else 
            stop = 0;
        if (stop > 5) {
            isSwitch = 0;
            init = 1;
            hingeCtrl.wantedSpeed = 0;
            hingeCtrl.revolutions = 0;
            wait = 0;
        }
    }
}

static void hinge_init(void)
{
    if (!init) {
        hingeCtrl.wantedSpeed = HINGE_ARM_SPD_MAX_RC * 1.1;
        whether_hinge_stop();
    }
    else {
        if (abs(GIMBAL_HINGE_SET_POS - hingeCtrl.revolutions) < 2) {
            hingeCtrl.wantedSpeed = 0;
            hingeCtrl.isInit = 1;
        }
        else
            hingeCtrl.wantedSpeed = (GIMBAL_HINGE_SET_POS - hingeCtrl.revolutions) > 0 ? -HINGE_SPD_MAX_RC : HINGE_SPD_MAX_RC;
    }
}
#endif

#ifdef GIMBAL_WITH_IMU

void gimbal_with_IMU_task(void const *pvParameters)
{
#ifdef MINER_GIMBAL_CHASSIS
    osDelay(ARM_TASK_INIT_TIME);
#endif
    init_gimbal_ctrls();
    osDelay(GIMBAL_TASK_INIT_TIME);
    #ifndef MINER
    rc_p = get_remote_control_point(); // 获取遥控器数据和NUC数据指针
    robotMode = get_robot_present_mode();
    #else
    betweenTwoSTMMessage_p = get_between_two_STM_message_point();
    robotMode = &(betweenTwoSTMMessage_p->robotMode);
    #endif
    nuc_p = get_nuc_control_point();
    // decode_serial((uint8_t*)nuc_p, &output);
    remoteControl_p=get_usart_remote_control_p();
    #ifndef MINER
    triggerCurrent_p = get_trigger_current_p(); // 获取shoot_task源文件里计算的M2006的电流。
    #endif
    while (1)
    {
        refresh_angle_states(); // 从传感器获得当前角度数据 
        get_control_angles();   // 从遥控器获得目标角度     
#ifdef MINER_GIMBAL_CHASSIS
        if (!hingeCtrl.isInit)
            hinge_init();
#endif
        limit_angles();
        if(gimbalYawCtrl.wantedAbsoluteAngle>1){
            testangle=1;
        }else{
            testangle=0;
        }
        
        calc_PID(); // 总是控制角度，双环，但测试时需要
#ifdef HERO
#ifdef ZERO_CURRENT_SAFE_GIMBAL
        CAN_cmd_gimbal(0, 0);
        CAN_cmd_yaw(0);
#else
        CAN_cmd_gimbal(-gimbalPitchCtrl.giveVolt); // 使用的反馈值来自IMU,和电机无关，不会正反馈
        CAN_cmd_yaw(gimbalYawCtrl.giveVolt);
#endif
#endif
#ifdef INFANTRY
#ifdef ZERO_CURRENT_SAFE_GIMBAL
        CAN_cmd_gimbal(0, 0);
        CAN_cmd_yaw(0);
#else
        CAN_cmd_gimbal(gimbalPitchCtrl.giveVolt, *triggerCurrent_p);
        CAN_cmd_yaw(gimbalYawCtrl.giveVolt);
#endif
#endif
#ifdef SENTRY
#ifdef ZERO_CURRENT_SAFE_GIMBAL
        CAN_cmd_gimbal(0, 0);
        CAN_cmd_yaw(0);
#else         //待测试
        CAN_cmd_gimbal(gimbalPitchCtrl.giveVolt, *triggerCurrent_p);
        CAN_cmd_yaw(gimbalYawCtrl.giveVolt);
#endif
#endif

// 摄像机pitch/yaw转+两根铰链
#ifdef MINER_GIMBAL_CHASSIS
    #ifdef ZERO_CURRENT_SAFE_GIMBAL
        CAN_cmd_camera_pitch(1, 0, 0);
        CAN_cmd_camera_yaw(2, 0, 0);
        CAN_cmd_camera_lifting(0);
        CAN_cmd_arm_lifting(0);
        #else
        CAN_cmd_camera_pitch(1, (-gimbalPitchCtrl.wantedAbsoluteAngle), DM4310_MOTOR_SPD_MAX);
        CAN_cmd_camera_yaw(2, gimbalYawCtrl.wantedAbsoluteAngle, DM4310_MOTOR_SPD_MAX);
        CAN_cmd_camera_lifting(hingeCtrl.giveVolt);
    #endif
#endif
    osDelay(GIMBAL_TASK_CTRL_TIME);
    }
}
#endif

#ifdef OLED_GIMBAL_WITH_IMU
void oled_gimbal_with_imu(void){
    OLED_printf(0,0,"yawAngle:%.4f,yawSpeed%.4f,pitchAngle%.4f,pitchSpeed%.4f",gimbalYawCtrl.nowAbsoluteAngle,gimbalYawCtrl.radSpeed,gimbalPitchCtrl.nowAbsoluteAngle,gimbalPitchCtrl.radSpeed);
    // OLED_printf(0,0,"YawAngle:%.4f,YawWantAngle:%.4f,YawSpeed%.4f,YawGiveout:%d",gimbalYawCtrl.nowAbsoluteAngle,gimbalYawCtrl.wantedAbsoluteAngle,gimbalYawCtrl.radSpeed,gimbalYawCtrl.giveVolt);
    // OLED_printf(0,0,"PitchAngle:%.4f,PitchWantAngle:%.4f,PitchSpeed%.4f,PitchGiveout:%d",gimbalPitchCtrl.nowAbsoluteAngle,gimbalPitchCtrl.wantedAbsoluteAngle,gimbalPitchCtrl.radSpeed,gimbalPitchCtrl.giveVolt);
}
#endif

#ifdef OLED_NUC_DECODED
void oled_nuc_decoded(void) {
    OLED_printf(0,0,"x: %.4f, y:%.4f, w:%.4f, pitch:%.4f, yaw:%.4f, shoot:%d, found:%d", 
                    nuc_p->vx, nuc_p->vy, nuc_p->w, nuc_p->pitch, nuc_p->yaw, nuc_p->shoot, nuc_p->found);

// typedef struct NUC_can_cmd_decoded_t
// {
//     float vx; // -1 ~ 1
//     float vy; // -1 ~ 1
//     float w; // -1 ~ 1

//     float pitch; // -0.3 ~ 0.3
//     float yaw; // -1 ~ 1
//     uint8_t shoot; // 0 or 1
//     uint8_t found; // 0 or 1
// }NUC_can_cmd_decoded_t;

}

#endif
