#include "gimbal_task.h"

#ifdef MINER_GIMBAL_CHASSIS

// 云台DM电机对象（非静态，供service_can.cpp中的CAN接收回调使用
DMMotor gimbal_yaw_motor(CAN_CAMERA_YAW_ID, 0x02, &hcan2, MotorType::DM4310);
DMMotor gimbal_pitch_motor(CAN_CAMERA_PITCH_ID, 0x01, &hcan2, MotorType::DM4310);

// 云台铰链电机对象（非静态，供service_can.cpp中的CAN接收回调使用
DJIMotor gimbal_hinge_motor(CAN_CAMERA_LIFTING_ID - 0x200, &hcan2, MotorType::DJI_C620);
static Pid hinge_speed_pid(PidMode::Position, M3508_HINGE_MOTOR_SPEED_PID_KP,
                           M3508_HINGE_MOTOR_SPEED_PID_KI, M3508_HINGE_MOTOR_SPEED_PID_KD,
                           HINGE_VOLT_MAX_OUT, HINGE_VOLT_MAX_IOUT);
static DJISpeedCtrl hinge_ctrl(&gimbal_hinge_motor, hinge_speed_pid);

enum HingeInitState : uint8_t {
    HINGE_INIT_DOWN = 0,
    HINGE_INIT_TO_MID = 1,
    HINGE_INIT_DONE = 2,
};
static HingeInitState hinge_init_state = HINGE_INIT_DOWN;

static betweenTwoSTM_t *between_two_stm_message_p;

static const uint8_t *robotMode;
// 控制指针
static const remote_control_t *remoteControl_p;  // 图传链路控制

static void init_gimbal_ctrls(void)
{
    // 初始化双板通讯链路
    init_gimbal_chassis_board_link();

    // 设置DM电机控制模式为位置速度模式
    for (uint8_t j = 0; j < 2; j++) {
        gimbal_yaw_motor.switchControlMode(DMControlMode::DMControlMode_POS_VEL);
        osDelay(10);
        gimbal_pitch_motor.switchControlMode(DMControlMode::DMControlMode_POS_VEL);
        osDelay(10);
    }

    // 使能DM电机
    for (uint8_t j = 0; j < 5; j++) {
        gimbal_yaw_motor.enable();
        osDelay(50);
        gimbal_pitch_motor.enable();
        osDelay(50);
    }
    
    gimbal_hinge_motor.setTargetVelocity(0.0f);
    hinge_init_state = HINGE_INIT_DOWN;
}

void motor_err_clear(void) {
    DMErr currentYawErrCode = gimbal_yaw_motor.getErrorCode();
    if (currentYawErrCode != DMErr::DMErr_ENABLE && 
        currentYawErrCode != DMErr::DMErr_DISABLE)
    {
        gimbal_yaw_motor.clearError();
        osDelay(1); // 防止 can 信箱溢出
    }

    DMErr currentPitchErrCode = gimbal_pitch_motor.getErrorCode();
    if (currentPitchErrCode != DMErr::DMErr_ENABLE && 
        currentPitchErrCode != DMErr::DMErr_DISABLE)
    {
        gimbal_pitch_motor.clearError();
        osDelay(1); // 防止 can 信箱溢出
    }
}

void motor_reenable(void)
{
    static uint8_t count = 0;
    count++;
    if (count % 100 == 0) { // 每100次调用使能一次电机
        if (gimbal_yaw_motor.getTemperature() < 80) // 电机温度正常
            gimbal_yaw_motor.enable();
        if (gimbal_pitch_motor.getTemperature() < 80)
            gimbal_pitch_motor.enable();
    }
}

void limit_angles(fp32 &yawTargetPos, fp32 &pitchTargetPos)
{
    // 绝对位置限幅
    limit_angle(radFormat(pitchTargetPos), pitchTargetPos, PITCH_LIMIT_RAD_MIN, PITCH_LIMIT_RAD_MAX);
    limit_angle(radFormat(yawTargetPos), yawTargetPos, YAW_LIMIT_RAD_MIN, YAW_LIMIT_RAD_MAX);
}

void get_control_angles(void)
{
    static int16_t yaw_channel = 0, pitch_channel = 0;
    static int16_t official_yaw_channel = 0, official_pitch_channel = 0, official_hinge_channel = 0;
    static bool hingeCtrlKey[2] = {0};
    static fp32 yawTargetPos = 0.0f;
    static fp32 pitchTargetPos = 0.0f;

    betweenTwoSTMMessage_deadband_limit(between_two_stm_message_p->rc_ch[RC_GIMBAL_YAW], yaw_channel, GIMBAL_RC_DEADLINE);
    betweenTwoSTMMessage_deadband_limit(
        between_two_stm_message_p->rc_ch[RC_GIMBAL_PITCH], pitch_channel, GIMBAL_RC_DEADLINE);
    betweenTwoSTMMessage_deadband_limit(
        between_two_stm_message_p->official_rc_ch[HANDLE_LEFT_LR], official_yaw_channel, GIMBAL_RC_DEADLINE);
    betweenTwoSTMMessage_deadband_limit(
        between_two_stm_message_p->official_rc_ch[HANDLE_LEFT_BF], official_pitch_channel, GIMBAL_RC_DEADLINE);
    betweenTwoSTMMessage_deadband_limit(
        between_two_stm_message_p->official_rc_ch[HANDLE_RIGHT_BF], official_hinge_channel, GIMBAL_RC_DEADLINE);
    
    // 云台yaw/pitch控制
    if (*robotMode != ROBOT_STATE_POWERLESS) {
        if (between_two_stm_message_p->official_has_control) {
            // 官方遥控器：在拥有控制权且拨杆 C/N 位置时，摇杆控制云台朝向；否则锁定当前位置
            if (between_two_stm_message_p->official_switch_position == OFFICIAL_REMOTE_SWITCH_C && 
                between_two_stm_message_p->official_chassis_mode == OFFICIAL_REMOTE_CHASSIS_MODE_ROTATE) {
                const fp32 speed_scale = (fp32)between_two_stm_message_p->official_speed_scale / 100.0f;
                yawTargetPos = gimbal_yaw_motor.getPosition() + official_yaw_channel * YAW_RC_SEN * speed_scale;
                // if (!between_two_stm_message_p->official_custom_button_left_down) {
                    pitchTargetPos = gimbal_pitch_motor.getPosition() - official_pitch_channel * PITCH_RC_SEN * speed_scale;
                // }
            }
        } else if (between_two_stm_message_p->whetherKeyChange) {
            // 键鼠控制
            yawTargetPos = gimbal_yaw_motor.getPosition() + between_two_stm_message_p->mouseX * YAW_MOUSE_SEN;
            pitchTargetPos = gimbal_pitch_motor.getPosition() - between_two_stm_message_p->mouseY * PITCH_MOUSE_SEN;

            // 遥控器控制
        } else if (!switch_is_down(between_two_stm_message_p->switch_A) && switch_is_up(between_two_stm_message_p->switch_B)) {
            yawTargetPos = gimbal_yaw_motor.getPosition() + (yaw_channel * YAW_RC_SEN);
            pitchTargetPos = gimbal_pitch_motor.getPosition() + (pitch_channel * PITCH_RC_SEN);
        }

        limit_angles(yawTargetPos, pitchTargetPos);
        
        gimbal_yaw_motor.setTargetPosition(yawTargetPos);
        gimbal_pitch_motor.setTargetPosition(pitchTargetPos);
    }
    
    // 铰链控制
    fp32 hingeTargetVel = 0.0f;
    if (*robotMode == ROBOT_STATE_POWERLESS) {
        hingeTargetVel = 0.0f;
    } else if (between_two_stm_message_p->official_has_control) {
        // C档按住左自定义键：右摇杆前后控制云台图传铰链升降；否则保持不控铰链
        if (between_two_stm_message_p->official_switch_position == OFFICIAL_REMOTE_SWITCH_C &&
            between_two_stm_message_p->official_chassis_mode == OFFICIAL_REMOTE_CHASSIS_MODE_ROTATE) {
            const fp32 speed_scale = (fp32)between_two_stm_message_p->official_speed_scale / 100.0f;
            hingeTargetVel = -official_hinge_channel * HINGE_RC_SEN * speed_scale;
        } else {
            hingeTargetVel = 0.0f;
        }
    } else if (between_two_stm_message_p->whetherKeyChange && !between_two_stm_message_p->chassisOrArm) {
        hingeCtrlKey[0] = (between_two_stm_message_p->keyboard_value & HINGE_UP) != 0;
        hingeCtrlKey[1] = (between_two_stm_message_p->keyboard_value & HINGE_DOWN) != 0;
        hingeTargetVel = -(hingeCtrlKey[0] - hingeCtrlKey[1]) * HINGE_DELTA_MAX_KEY;
    } else {
        if (!switch_is_down(between_two_stm_message_p->switch_A) &&
            switch_is_mid(between_two_stm_message_p->switch_B)) {
            hingeTargetVel = pitch_channel * HINGE_RC_SEN;
        }
    }
    gimbal_hinge_motor.setTargetVelocity(hingeTargetVel);
    
}

void CAN_cmd_all(void)
{
    gimbal_yaw_motor.setTargetVelocity(DM4310_MOTOR_SPD_MAX);
    gimbal_pitch_motor.setTargetVelocity(DM4310_MOTOR_SPD_MAX);
    
    // 发送控制命令
    gimbal_yaw_motor.controlPosVel();
    osDelay(2);
    gimbal_pitch_motor.controlPosVel();
    
    // 铰链控制
    djiMotorControl(&hcan2, &gimbal_hinge_motor);

}

static bool whether_hinge_stop(void)
{
    static uint8_t isSwitch = 0, stop = 0, wait = 0;
    fp32 nowHingeSpeed = 0.0f;
    deadband_limit(gimbal_hinge_motor.getVelocity(), nowHingeSpeed, HINGE_MOTOR_SPEED_DEADLINE);
    nowHingeSpeed = std::fabs(static_cast<double>(nowHingeSpeed));
    wait++;
    if (wait <= GIMBAL_HINGE_INIT_WAIT_TICKS)
        return false;

    if (isSwitch == 0 && nowHingeSpeed > HINGE_MOTOR_SPEED_DEADLINE)
        isSwitch = 1;
    else if (isSwitch == 1 && nowHingeSpeed == 0.0f) {
        isSwitch = 0;
        stop = 0;
        wait = 0;
        return true;
    }

    if (nowHingeSpeed < HINGE_MOTOR_SPEED_DEADLINE)
        stop++;
    else
        stop = 0;

    if (stop > GIMBAL_HINGE_INIT_STOP_TICKS) {
        isSwitch = 0;
        stop = 0;
        wait = 0;
        return true;
    }

    return false;
}

static void hinge_init(void)
{
    switch (hinge_init_state) {
    case HINGE_INIT_DOWN:
        gimbal_hinge_motor.setTargetVelocity(HINGE_SPD_MAX_RC);
        if (whether_hinge_stop()) {
            gimbal_hinge_motor.setTargetVelocity(0.0f);
            gimbal_hinge_motor.resetPosition(); // 触底后置零
            hinge_init_state = HINGE_INIT_TO_MID;
        }
        break;
    case HINGE_INIT_TO_MID: {
        // 铰链上升速度为负值，向负位置运动，此处目标位置取负号
        fp32 err = GIMBAL_HINGE_SET_POS - gimbal_hinge_motor.getPosition();
        if (std::abs(err) < GIMBAL_HINGE_INIT_POS_TOL) {
            gimbal_hinge_motor.setTargetVelocity(0.0f);
            hinge_init_state = HINGE_INIT_DONE;
        } else {
            gimbal_hinge_motor.setTargetVelocity(err < 0 ? HINGE_SPD_MAX_RC : -HINGE_SPD_MAX_RC);
        }
    } break;
    default:
        break;
    }
}

extern "C" void gimbal_with_IMU_task(void const *pvParameters)
{
    osDelay(DELTA_GIMBAL_BOARD_INIT_TIME);

    osDelay(ARM_TASK_INIT_TIME);

    init_gimbal_ctrls();
    osDelay(GIMBAL_TASK_INIT_TIME);
    
    // 获取接收缓冲区指针
    between_two_stm_message_p = get_board_comm_rx_data();
    robotMode = &(between_two_stm_message_p->robotMode);
    remoteControl_p = get_usart_remote_control_p();
    
    while (1) {
#ifdef GIMBAL_ERR_AUTO_CLEAR
        motor_err_clear(); // 周期性清除错误标志（预防偶发错误导致的失控
#endif
        motor_reenable();
        get_control_angles();    // 获取目标角度

        if (hinge_init_state != HINGE_INIT_DONE)
            hinge_init();

        hinge_ctrl.update();

#ifdef ZERO_CURRENT_SAFE_GIMBAL
        // 安全模式：发送零控制
        gimbal_yaw_motor.setTargetPosition(gimbal_yaw_motor.getPosition());
        gimbal_yaw_motor.setTargetVelocity(0.0f);
        gimbal_pitch_motor.setTargetPosition(gimbal_pitch_motor.getPosition());
        gimbal_pitch_motor.setTargetVelocity(0.0f);
        gimbal_yaw_motor.controlPosVel();
        osDelay(2);
        gimbal_pitch_motor.controlPosVel();
        gimbal_hinge_motor.setTargetVelocity(0.0f);
        hinge_ctrl.update();
        djiMotorControl(&hcan2, &gimbal_hinge_motor);
#else
        CAN_cmd_all();  // 发送控制命令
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
                "mx:%d my:%d mz:%d l:%d r:%d key:%u",
                remoteControl_p->mouse_x,
                remoteControl_p->mouse_y,
                remoteControl_p->mouse_z,
                remoteControl_p->left_button_down,
                remoteControl_p->right_button_down,
                remoteControl_p->keyboard_value);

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
