#include "gimbal_task.h"

static const NUC_can_cmd_decoded_t *nuc_p;       // NUC数据解码指针

#ifdef MINER_GIMBAL_CHASSIS

// 云台DM电机对象（非静态，供service_can.cpp中的CAN接收回调使用
DMMotor gimbalYawMotor(CAN_CAMERA_YAW_ID, 0x02, &hcan2, MotorType::DM4310);
DMMotor gimbalPitchMotor(CAN_CAMERA_PITCH_ID, 0x01, &hcan2, MotorType::DM4310);

// 云台铰链电机对象（非静态，供service_can.cpp中的CAN接收回调使用
DJIMotor gimbalHingeMotor(CAN_CAMERA_LIFTING_ID - 0x200, &hcan2, MotorType::DJI_C620);
static Control::Pid hinge_speed_pid(Control::PidMode::Position, M3508_HINGE_MOTOR_SPEED_PID_KP,
                                     M3508_HINGE_MOTOR_SPEED_PID_KI, M3508_HINGE_MOTOR_SPEED_PID_KD,
                                     HINGE_VOLT_MAX_OUT, HINGE_VOLT_MAX_IOUT);
static Control::DJISpeedCtrl hinge_ctrl(&gimbalHingeMotor, hinge_speed_pid);

uint8_t init = 0;  // 铰链初始化下降

// ========== 控制状态变量 ==========
// struct GimbalState {
//     float yaw_target_angle = 0.0f;
//     float pitch_target_angle = 0.0f;
//     bool zero_output = false;
//     bool hinge_init = false;
//     int16_t hinge_revolutions = 0;
// };
// static GimbalState gimbal_state;

static betweenTwoSTM_t *betweenTwoSTMMessage_p;

static const uint8_t *robotMode;
// 控制指针
// static const fromNUC_t *nuc_p; // NUC数据位置。未来制造全自动机器人时需要
static const remote_control_t *remoteControl_p;  // 图传链路控制

static void init_gimbal_ctrls(void)
{
    // 初始化双板通讯链路
    init_gimbal_chassis_board_link();

    // 使能DM电机
    for (uint8_t j = 0; j < 5; j++) {
        gimbalYawMotor.enable();
        osDelay(50);
        gimbalPitchMotor.enable();
        osDelay(50);
    }
    
    // 设置DM电机控制模式为位置速度模式
    gimbalYawMotor.switchControlMode(DMControlMode::DMControlMode_POS_VEL);
    gimbalPitchMotor.switchControlMode(DMControlMode::DMControlMode_POS_VEL);
    
    gimbalHingeMotor.setTargetVelocity(0.0f);
    init = 0;
}

void motor_reenable(void)
{
    static uint8_t count = 0;
    count++;
    if (count % 100 == 0) { // 每100次调用使能一次电机
        if (gimbalYawMotor.getTemperature() < 80) // 电机温度正常
            gimbalYawMotor.enable();
        if (gimbalPitchMotor.getTemperature() < 80)
            gimbalPitchMotor.enable();
    }
}

fp32 radFormat(fp32 rawAngle)
{
    while (rawAngle > PI) rawAngle -= (2 * PI);
    while (rawAngle < (-PI)) rawAngle += (2 * PI);
    return rawAngle;
}

void limit_angles(fp32 &yawTargetPos, fp32 &pitchTargetPos)
{
    // 绝对位置限幅
    limit_angle(radFormat(pitchTargetPos), pitchTargetPos, PITCH_LIMIT_RAD_MIN, PITCH_LIMIT_RAD_MAX);
    limit_angle(radFormat(yawTargetPos), yawTargetPos, YAW_LIMIT_RAD_MIN, YAW_LIMIT_RAD_MAX);
}

void get_control_angles(void)
{
    static fp32 Manual_selfTargetOffsetPitch = 0, Manual_selfTargetOffsetYaw = 0;
    static int16_t yaw_channel = 0, pitch_channel = 0;
    static uint8_t hingeCtrlKey[2] = {0};

    betweenTwoSTMMessage_deadband_limit(betweenTwoSTMMessage_p->rc_ch[RC_GIMBAL_YAW], yaw_channel, GIMBAL_RC_DEADLINE); // ？
    betweenTwoSTMMessage_deadband_limit(
        betweenTwoSTMMessage_p->rc_ch[RC_GIMBAL_PITCH], pitch_channel, GIMBAL_RC_DEADLINE); // ？

    // static uint8_t lastMode = ROBOT_STATE_POWERLESS;
    
    // 使用SASML中间件库的控制逻辑
    // if (lastMode != (*robotMode)) {
    //     gimbal_state.yaw_target_angle = gimbalYawMotor.getPosition();
    //     gimbal_state.pitch_target_angle = gimbalPitchMotor.getPosition();
    // }
    // lastMode = *robotMode;
    
    // 云台yaw/pitch控制
    fp32 yawTargetPos = 0.0f;
    fp32 pitchTargetPos = 0.0f;
    if (*robotMode != ROBOT_STATE_POWERLESS) {
        yawTargetPos = gimbalYawMotor.getPosition() + betweenTwoSTMMessage_p->mouseX * YAW_MOUSE_SEN * 0.5f;
        pitchTargetPos = gimbalPitchMotor.getPosition() + betweenTwoSTMMessage_p->mouseY * PITCH_MOUSE_SEN * 3.0f;
        
        if (!switch_is_down(betweenTwoSTMMessage_p->switch_A) && switch_is_up(betweenTwoSTMMessage_p->switch_B)) {
            yawTargetPos = gimbalYawMotor.getPosition() + (yaw_channel * YAW_RC_SEN) / 2.0f;
            pitchTargetPos = gimbalPitchMotor.getPosition() + (pitch_channel * PITCH_RC_SEN) / 2.0f;
        }

        limit_angles(yawTargetPos, pitchTargetPos);
        
        gimbalYawMotor.setTargetPosition(yawTargetPos);
        gimbalPitchMotor.setTargetPosition(pitchTargetPos);
    }
    
    // 铰链控制
    fp32 hingeTargetVel = 0.0f;
    if (*robotMode == ROBOT_STATE_POWERLESS) {
        hingeTargetVel = 0.0f;
    } else if (betweenTwoSTMMessage_p->whetherKeyChange && !betweenTwoSTMMessage_p->chassisOrArm) {
        hingeCtrlKey[0] = remoteControl_p->keyboard_value & HINGE_UP;
        hingeCtrlKey[1] = remoteControl_p->keyboard_value & HINGE_DOWN;
        hingeTargetVel = (hingeCtrlKey[0] - hingeCtrlKey[1]) * HINGE_DELTA_MAX_KEY;
    } else {
        if (switch_is_up(betweenTwoSTMMessage_p->switch_A) &&
            switch_is_mid(betweenTwoSTMMessage_p->switch_B)) {
            hingeTargetVel = pitch_channel * HINGE_RC_SEN;
        }
    }
    gimbalHingeMotor.setTargetVelocity(hingeTargetVel);
    
}

void CAN_cmd_all(void)
{
    gimbalYawMotor.setTargetVelocity(DM4310_MOTOR_SPD_MAX);
    gimbalPitchMotor.setTargetVelocity(DM4310_MOTOR_SPD_MAX);
    
    // 发送控制命令
    gimbalYawMotor.controlPosVel();
    osDelay(2);
    gimbalPitchMotor.controlPosVel();
    
    // 铰链控制
    djiMotorControl(&hcan2, &gimbalHingeMotor);

}

static void whether_hinge_stop(void)
{
    static uint8_t isSwitch = 0, stop = 0, wait = 0;
    fp32 nowHingeSpeed = 0.0f;
    deadband_limit(gimbalHingeMotor.getVelocity(), nowHingeSpeed, HINGE_MOTOR_SPEED_DEADLINE);
    nowHingeSpeed = std::fabs(static_cast<double>(nowHingeSpeed));
    wait++;
    if (wait > 20) {
        if (isSwitch == 0 && nowHingeSpeed > HINGE_MOTOR_SPEED_DEADLINE)
            isSwitch = 1;
        else if (isSwitch == 1 && nowHingeSpeed == 0.0f) {
            isSwitch = 0;
            init = true;
            gimbalHingeMotor.setTargetVelocity(0.0f);
            wait = 0;
        }
        if (nowHingeSpeed < HINGE_MOTOR_SPEED_DEADLINE)
            stop++;
        else
            stop = 0;
        if (stop > 5) {
            isSwitch = 0;
            init = true;
            gimbalHingeMotor.setTargetVelocity(0.0f);
            wait = 0;
        }
    }
}

static void hinge_init(void)
{
    if (!init) {
        gimbalHingeMotor.setTargetVelocity(HINGE_ARM_SPD_MAX_RC * 1.1f);
        whether_hinge_stop();
    } else {
        if (std::abs(GIMBAL_HINGE_SET_POS - gimbalHingeMotor.getPosition()) < 2) {
            gimbalHingeMotor.setTargetVelocity(0.0f);
            init = true;
        } else {
            gimbalHingeMotor.setTargetVelocity((GIMBAL_HINGE_SET_POS - gimbalHingeMotor.getPosition()) > 0 ? -HINGE_SPD_MAX_RC : HINGE_SPD_MAX_RC);
        }
    }
}

#ifdef GIMBAL_WITH_IMU

extern "C" void gimbal_with_IMU_task(void const *pvParameters)
{
    osDelay(ARM_TASK_INIT_TIME);

    init_gimbal_ctrls();
    osDelay(GIMBAL_TASK_INIT_TIME);
    
    // 获取接收缓冲区指针
    betweenTwoSTMMessage_p = get_board_comm_rx_data();
    robotMode = &(betweenTwoSTMMessage_p->robotMode);
#ifdef USE_USART
    nuc_p = get_nuc_control_point();
#endif
    remoteControl_p = get_usart_remote_control_p();
    
    while (1) {
        motor_reenable();
        get_control_angles();    // 获取目标角度

        if (!init) hinge_init();

#ifdef ZERO_CURRENT_SAFE_GIMBAL
        // 安全模式：发送零控制
        gimbalYawMotor.setTargetPosition(gimbalYawMotor.getPosition());
        gimbalYawMotor.setTargetVelocity(0.0f);
        gimbalPitchMotor.setTargetPosition(gimbalPitchMotor.getPosition());
        gimbalPitchMotor.setTargetVelocity(0.0f);
        gimbalYawMotor.controlPosVel();
        osDelay(2);
        gimbalPitchMotor.controlPosVel();
        gimbalHingeMotor.setTargetVelocity(0.0f);
        hinge_ctrl.update();
        djiMotorControl(&hcan2, &gimbalHingeMotor);
#else
        CAN_cmd_all();  // 发送控制命令
#endif

#endif
        osDelay(GIMBAL_TASK_CTRL_TIME);
    }
}

#ifdef OLED_GIMBAL_WITH_IMU
void oled_gimbal_with_imu(void)
{
    OLED_printf(0,
                0,
                "yawAngle:%.4f,yawSpeed%.4f,pitchAngle%.4f,pitchSpeed%.4f",
                gimbalYawCtrl.nowAbsoluteAngle,
                gimbalYawCtrl.radSpeed,
                gimbalPitchCtrl.nowAbsoluteAngle,
                gimbalPitchCtrl.radSpeed);
    // OLED_printf(0,0,"YawAngle:%.4f,YawWantAngle:%.4f,YawSpeed%.4f,YawGiveout:%d",gimbalYawCtrl.nowAbsoluteAngle,gimbalYawCtrl.wantedAbsoluteAngle,gimbalYawCtrl.radSpeed,gimbalYawCtrl.giveVolt);
    // OLED_printf(0,0,"PitchAngle:%.4f,PitchWantAngle:%.4f,PitchSpeed%.4f,PitchGiveout:%d",gimbalPitchCtrl.nowAbsoluteAngle,gimbalPitchCtrl.wantedAbsoluteAngle,gimbalPitchCtrl.radSpeed,gimbalPitchCtrl.giveVolt);
}
#endif

#endif

#ifdef OLED_NUC_DECODED
extern "C" void oled_nuc_decoded(void)
{
    OLED_printf(0,
                0,
                "x: %.4f, y:%.4f, w:%.4f, pitch:%.4f, yaw:%.4f, shoot:%d, found:%d",
                nuc_p->vx,
                nuc_p->vy,
                nuc_p->w,
                nuc_p->pitch,
                nuc_p->yaw,
                nuc_p->shoot,
                nuc_p->found);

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
