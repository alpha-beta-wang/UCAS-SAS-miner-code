#include "chassis_task.h"

#ifdef MINER_GIMBAL_CHASSIS

// 使用桥接头文件包含SASML库，避免与components/controller/pid.h冲突
#include "sasml_bridge.h"

extern DMMotor gimbal_yaw_motor; // 获取云台控制角度需访问云台电机对象

extern CAN_HandleTypeDef hcan1;

// 底盘电机对象（全局，供CAN接收回调使用
DJIMotor chassis_motor_lf(1, &hcan1, MotorType::DJI_C620);  // 左前
DJIMotor chassis_motor_rf(2, &hcan1, MotorType::DJI_C620);  // 右前
DJIMotor chassis_motor_lb(3, &hcan1, MotorType::DJI_C620);  // 左后
DJIMotor chassis_motor_rb(4, &hcan1, MotorType::DJI_C620);  // 右后

/**
 * @brief 麦克纳姆轮底盘控制类
 * 
 * 封装4个3508电机的麦克纳姆轮底盘控制，包括：
 * - 运动学解算（云台坐标系运动速度到各轮子速度转换），支持 3 种构型
 * - 一阶低通滤波
 * - 速度闭环控制
 * - CAN通信发送控制命令
 * @note 需要在控制周期内调用 update_control() 方法以保证滤波和PID控制的正确运行
 */
class MecanumChassis
{
public:
    // 麦克纳姆轮安装方式
    typedef enum
    {
        MECANUM_X_TYPE,          // X型：左前A型 （辊子方向 \）  右前B型 /  左后B型 /  右后A型 \ //
        MECANUM_X_MIRROR_TYPE,   // 镜像X型：左前B/  右前A\  左后A\  右后B/
        MECANUM_O_TYPE           // O型：左前A  右前A  左后B  右后B
    } MecanumWheelType_e;

    /**
     * @brief 构造函数
     * @param hcan CAN总线句柄指针
     * @param id_lf 左前轮电机ID
     * @param id_rf 右前轮电机ID
     * @param id_lb 左后轮电机ID
     * @param id_rb 右后轮电机ID
     * @param wheel_type 麦轮安装方式
     */
    MecanumChassis(CAN_HandleTypeDef* hcan, 
                   uint8_t id_lf, uint8_t id_rf, 
                   uint8_t id_lb, uint8_t id_rb,
                   MecanumWheelType_e wheel_type);
    
    /**
     * @brief 设置云台角度获取回调函数（支持根据云台电机的不同类型，自定义角度 get 函数
     * @param callback 返回云台相对底盘角度(弧度制)的函数指针
     */
    void setGimbalAngleCallback(fp32 (*callback)());
    
    /**
     * @brief 设置目标速度（云台坐标系）
     * @param vx_cmd X方向速度 (m/s)
     * @param vy_cmd Y方向速度 (m/s)
     * @param w_cmd 旋转角速度 (rad/s)
     */
    void setVelocity(fp32 vx_cmd, fp32 vy_cmd, fp32 w_cmd);
    
    /**
     * @brief 更新控制（内部自动进行滤波、运动学解算、PID控制）
     * 应在控制周期内调用
     */
    void update_control();
    
    /**
     * @brief 发送零电流命令（停止
     */
    void stop();
    
private:
    // 底盘电机对象指针（指向全局对象）
    DJIMotor* motor_lf;
    DJIMotor* motor_rf;
    DJIMotor* motor_lb;
    DJIMotor* motor_rb;
    
    // can
    CAN_HandleTypeDef* hcan;
    
    // 麦轮安装方式
    MecanumWheelType_e wheel_type;
    
    // PID控制器和速度控制器
    Pid speedPidLF;
    Pid speedPidRF;
    Pid speedPidLB;
    Pid speedPidRB;
    DJISpeedCtrl ctrlLF;
    DJISpeedCtrl ctrlRF;
    DJISpeedCtrl ctrlLB;
    DJISpeedCtrl ctrlRB;
    
    // 一阶低通滤波
    first_order_filter_type_t vx_filter, vy_filter, w_filter;
    
    // 当前控制量（滤波前
    fp32 vx_cmd, vy_cmd, w_cmd;
    
    // 当前控制量（滤波后
    fp32 vx, vy, w;
    
    // 云台角度获取函数指针
    fp32 (*getGimbalAngle)();
    
    /**
     * @brief 一阶低通滤波
     */
    void applyFilter();
    
    /**
     * @brief 运动学解算：云台坐标系速度 -> 各轮子速度
     */
    void calcWheelSpeeds();
};

// 默认云台角度回调（返回0
static fp32 defaultGimbalAngle() { return 0.0f; }

MecanumChassis::MecanumChassis(CAN_HandleTypeDef* hcan, 
                               uint8_t id_lf, uint8_t id_rf, 
                               uint8_t id_lb, uint8_t id_rb,
                               MecanumChassis::MecanumWheelType_e wheel_type)
    : motor_lf(&chassis_motor_lf)
    , motor_rf(&chassis_motor_rf)
    , motor_lb(&chassis_motor_lb)
    , motor_rb(&chassis_motor_rb)
    , hcan(hcan)
    , wheel_type(wheel_type)
    , speedPidLF(PidMode::Position, M3508_MOTOR_SPEED_PID_KP, M3508_MOTOR_SPEED_PID_KI, 
                 M3508_MOTOR_SPEED_PID_KD, M3508_MOTOR_SPEED_PID_MAX_OUT, M3508_MOTOR_SPEED_PID_MAX_IOUT)
    , speedPidRF(PidMode::Position, M3508_MOTOR_SPEED_PID_KP, M3508_MOTOR_SPEED_PID_KI, 
                 M3508_MOTOR_SPEED_PID_KD, M3508_MOTOR_SPEED_PID_MAX_OUT, M3508_MOTOR_SPEED_PID_MAX_IOUT)
    , speedPidLB(PidMode::Position, M3508_MOTOR_SPEED_PID_KP, M3508_MOTOR_SPEED_PID_KI, 
                 M3508_MOTOR_SPEED_PID_KD, M3508_MOTOR_SPEED_PID_MAX_OUT, M3508_MOTOR_SPEED_PID_MAX_IOUT)
    , speedPidRB(PidMode::Position, M3508_MOTOR_SPEED_PID_KP, M3508_MOTOR_SPEED_PID_KI, 
                 M3508_MOTOR_SPEED_PID_KD, M3508_MOTOR_SPEED_PID_MAX_OUT, M3508_MOTOR_SPEED_PID_MAX_IOUT)
    , ctrlLF(motor_lf, speedPidLF)
    , ctrlRF(motor_rf, speedPidRF)
    , ctrlLB(motor_lb, speedPidLB)
    , ctrlRB(motor_rb, speedPidRB)
    , vx_cmd(0), vy_cmd(0), w_cmd(0)
    , vx(0), vy(0), w(0)
    , getGimbalAngle(defaultGimbalAngle)
{
    // 初始化滤波
    const static fp32 chassis_v_order_filter[1] = {CHASSIS_ACCEL_SPEED_NUM};
    const static fp32 chassis_w_order_filter[1] = {CHASSIS_ACCEL_W_NUM};
    first_order_filter_init(&vx_filter, CHASSIS_CONTROL_TIME_MS, chassis_v_order_filter);
    first_order_filter_init(&vy_filter, CHASSIS_CONTROL_TIME_MS, chassis_v_order_filter);
    first_order_filter_init(&w_filter, CHASSIS_CONTROL_TIME_MS, chassis_w_order_filter);
}

void MecanumChassis::setGimbalAngleCallback(fp32 (*callback)())
{
    if (callback) {
        getGimbalAngle = callback;
    }
}

void MecanumChassis::setVelocity(fp32 vx_cmd, fp32 vy_cmd, fp32 w_cmd)
{
    this->vx_cmd = vx_cmd;
    this->vy_cmd = vy_cmd;
    this->w_cmd = w_cmd;
}

void MecanumChassis::applyFilter()
{
    // 一阶低通滤波
    first_order_filter_cali(&vx_filter, vx_cmd);
    first_order_filter_cali(&vy_filter, vy_cmd);
    first_order_filter_cali(&w_filter, w_cmd);
    
    vx = vx_filter.out;
    vy = vy_filter.out;
    w = w_filter.out;
}

void MecanumChassis::calcWheelSpeeds()
{
    // 获取云台相对底盘的角度
    fp32 gimbalAngle = getGimbalAngle();
    
    // 坐标系变换
    fp32 sin_yaw = arm_sin_f32(gimbalAngle);
    fp32 cos_yaw = arm_cos_f32(gimbalAngle);
    
    fp32 vx_chassis = cos_yaw * vx - sin_yaw * vy;
    fp32 vy_chassis = sin_yaw * vx + cos_yaw * vy;
    fp32 w_chassis = w;
    
    fp32 wheelSpeedLF, wheelSpeedRF, wheelSpeedLB, wheelSpeedRB;
    
    // 根据不同安装方式进行运动学解算
    switch (wheel_type)
    {
        case MECANUM_X_TYPE:
            // X型：左前A\  右前B/  左后B/  右后A\ 
            wheelSpeedLF = (vx_chassis - vy_chassis - w_chassis * CHASSIS_RX_ADD_RY) / WHEEL_PERIMETER;
            wheelSpeedRF = (-vx_chassis - vy_chassis - w_chassis * CHASSIS_RX_ADD_RY) / WHEEL_PERIMETER;
            wheelSpeedLB = (-vx_chassis + vy_chassis - w_chassis * CHASSIS_RX_ADD_RY) / WHEEL_PERIMETER;
            wheelSpeedRB = (vx_chassis + vy_chassis - w_chassis * CHASSIS_RX_ADD_RY) / WHEEL_PERIMETER;
            break;
            
        case MECANUM_X_MIRROR_TYPE:
            // 镜像X型：左前B  右前A  左后A\  右后B/
            wheelSpeedLF = (-vx_chassis - vy_chassis - w_chassis * CHASSIS_RX_ADD_RY) / WHEEL_PERIMETER;
            wheelSpeedRF = (vx_chassis - vy_chassis - w_chassis * CHASSIS_RX_ADD_RY) / WHEEL_PERIMETER;
            wheelSpeedLB = (vx_chassis + vy_chassis - w_chassis * CHASSIS_RX_ADD_RY) / WHEEL_PERIMETER;
            wheelSpeedRB = (-vx_chassis + vy_chassis - w_chassis * CHASSIS_RX_ADD_RY) / WHEEL_PERIMETER;
            break;
            
        case MECANUM_O_TYPE:
            // O型：左前A  右前A  左后B  右后B
            wheelSpeedLF = (vx_chassis - w_chassis * CHASSIS_RX_ADD_RY) / WHEEL_PERIMETER;
            wheelSpeedRF = (vx_chassis - w_chassis * CHASSIS_RX_ADD_RY) / WHEEL_PERIMETER;
            wheelSpeedLB = (vx_chassis + w_chassis * CHASSIS_RX_ADD_RY) / WHEEL_PERIMETER;
            wheelSpeedRB = (vx_chassis + w_chassis * CHASSIS_RX_ADD_RY) / WHEEL_PERIMETER;
            break;
            
        default:
            // 默认使用X型
            wheelSpeedLF = (vx_chassis - vy_chassis - w_chassis * CHASSIS_RX_ADD_RY) / WHEEL_PERIMETER;
            wheelSpeedRF = (-vx_chassis - vy_chassis - w_chassis * CHASSIS_RX_ADD_RY) / WHEEL_PERIMETER;
            wheelSpeedLB = (-vx_chassis + vy_chassis - w_chassis * CHASSIS_RX_ADD_RY) / WHEEL_PERIMETER;
            wheelSpeedRB = (vx_chassis + vy_chassis - w_chassis * CHASSIS_RX_ADD_RY) / WHEEL_PERIMETER;
            break;
    }
    
    // 设置目标速度
    motor_lf->setTargetVelocity(wheelSpeedLF);
    motor_rf->setTargetVelocity(wheelSpeedRF);
    motor_lb->setTargetVelocity(wheelSpeedLB);
    motor_rb->setTargetVelocity(wheelSpeedRB);
}

void MecanumChassis::update_control()
{
    // 滤波
    applyFilter();
    
    // 运动学解算
    calcWheelSpeeds();
    
    // 速度闭环控制和指令发送
    ctrlLF.update();
    ctrlRF.update();
    ctrlLB.update();
    ctrlRB.update();

    DJIMotor* motors[4] = {motor_lf, motor_rf, motor_lb, motor_rb};
    djiMotorControl(hcan, motors);
}

void MecanumChassis::stop()
{
    motor_lf->setTargetVelocity(0.0f);
    motor_rf->setTargetVelocity(0.0f);
    motor_lb->setTargetVelocity(0.0f);
    motor_rb->setTargetVelocity(0.0f);

    DJIMotor* motors[4] = {motor_lf, motor_rf, motor_lb, motor_rb};
    djiMotorControl(hcan, motors);
}

static MecanumChassis* chassis = NULL; // 使用指针，创建对象时使用 new 在堆上分配空间，避免占用过多栈空间导致可能的爆栈

/**
 * @brief 从双板通讯数据解析底盘控制量
 * @param msg 双板通讯接收到的数据
 * @param robotMode 机器人模式
 * @param vx 输出：X方向速度
 * @param vy 输出：Y方向速度
 * @param w 输出：旋转角速度
 */
static void parseChassisControl(const betweenTwoSTM_t* msg, uint8_t robotMode,
                                fp32& vx, fp32& vy, fp32& w)
{
    vx = 0;
    vy = 0;
    w = 0;

    static bool chassis_control_key[6] = {0}; // W、S、A、D、Q、E 键状态缓存
    
    if (robotMode == ROBOT_STATE_POWERLESS) {
        return;
    }
    else{
        // 官方遥控器
        if (msg->official_has_control) {
            if (msg->official_switch_position == OFFICIAL_REMOTE_SWITCH_C) {
                int16_t vx_channel = 0;
                int16_t lateral_channel = 0;
                int16_t w_channel = 0;
                const fp32 speed_scale = (fp32)msg->official_speed_scale / 100.0f;

                betweenTwoSTMMessage_deadband_limit(msg->official_rc_ch[RC_CHASSIS_X], vx_channel, CHASSIS_RC_DEADLINE);
                betweenTwoSTMMessage_deadband_limit(msg->official_rc_ch[RC_CHASSIS_Y_OR_W], lateral_channel, CHASSIS_RC_DEADLINE);
                betweenTwoSTMMessage_deadband_limit(msg->official_rc_ch[HANDLE_RIGHT_LR], w_channel, CHASSIS_RC_DEADLINE);

                // vx =  vx_channel * CHASSIS_SPEED_OFFICIAL_RC * speed_scale;
                // if (msg->official_chassis_mode == OFFICIAL_REMOTE_CHASSIS_MODE_TRANSLATE) {
                //     vy = -lateral_channel * CHASSIS_SPEED_OFFICIAL_RC * speed_scale;
                //     w = lateral_channel * CHASSIS_OMEGA_OFFICIAL_RC * speed_scale;
                // } else {
                    
                // }
                if (msg->official_chassis_mode == OFFICIAL_REMOTE_CHASSIS_MODE_TRANSLATE) {
                    if (vx_channel < 0) {
                        vx =  vx_channel * CHASSIS_SPEED_OFFICIAL_RC * speed_scale;
                        vy = -lateral_channel * CHASSIS_SPEED_OFFICIAL_RC * speed_scale;
                        w = (-vx_channel + lateral_channel + w_channel) * CHASSIS_OMEGA_OFFICIAL_RC * speed_scale;
                    } else {
                        vx =  vx_channel * CHASSIS_SPEED_OFFICIAL_RC * speed_scale;
                        vy = -lateral_channel * CHASSIS_SPEED_OFFICIAL_RC * speed_scale;
                        w = (-0.5f * vx_channel + lateral_channel + w_channel) * CHASSIS_OMEGA_OFFICIAL_RC * speed_scale;
                    }
                } else {
                    
                }
            }
            return;
        }
        // 键盘
        if (msg->whetherKeyChange && !msg->chassisOrArm) {
            chassis_control_key[0] = (msg->keyboard_value & CHASSIS_FORTH) != 0;
            chassis_control_key[1] = (msg->keyboard_value & CHASSIS_BACK) != 0;
            chassis_control_key[2] = (msg->keyboard_value & CHASSIS_LEFT_MOVE) != 0;
            chassis_control_key[3] = (msg->keyboard_value & CHASSIS_RIGHT_MOVE) != 0;
            chassis_control_key[4] = (msg->keyboard_value & CHASSIS_RIGHT_ROTATE) != 0;
            chassis_control_key[5] = (msg->keyboard_value & CHASSIS_LEFT_ROTATE) != 0;

            vx = (chassis_control_key[0] - chassis_control_key[1]) * CHASSIS_KEYBOARD_SPEED;
            vy = (chassis_control_key[2] - chassis_control_key[3]) * CHASSIS_KEYBOARD_SPEED;
            w = (chassis_control_key[5] - chassis_control_key[4]) * CHASSIS_KEYBOARD_OMEGA;
        }
        // 遥控器
        else {
            int16_t vx_channel = 0, vy_channel = 0, w_channel = 0;
            
            // X通道死区处理
            betweenTwoSTMMessage_deadband_limit(msg->rc_ch[RC_CHASSIS_X], vx_channel, CHASSIS_RC_DEADLINE);
            
            // Y通道或旋转通道（根据拨杆位置）
            if (switch_is_mid(msg->switch_A)) {
                // 中档：旋转控制
                rc_deadband_limit(msg->rc_ch[RC_CHASSIS_Y_OR_W], w_channel, CHASSIS_RC_DEADLINE);
                vy_channel = 0;
            } else if (switch_is_up(msg->switch_A)) {
                // 上档：平移控制
                betweenTwoSTMMessage_deadband_limit(msg->rc_ch[RC_CHASSIS_Y_OR_W], vy_channel, CHASSIS_RC_DEADLINE);
                w_channel = 0;
            }
            
            if (!switch_is_down(msg->switch_A)) {
                vx = vx_channel * CHASSIS_SPEED_RC;
                vy = -vy_channel * CHASSIS_SPEED_RC;
                w = -w_channel * CHASSIS_OMEGA_RC;
            }
        }
    }
}

static fp32 getGimbalYawAngle()
{
    return gimbal_yaw_motor.getPosition();
}

extern "C" void chassis_task(void const *pvParameters)
{
    osDelay(CHASSIS_TASK_INIT_TIME);  // 等待系统初始化
    
    chassis = new MecanumChassis(&hcan1, 
                                 CAN_3508_M1_ID - CAN_CHASSIS_ALL_ID, 
                                 CAN_3508_M2_ID - CAN_CHASSIS_ALL_ID, 
                                 CAN_3508_M3_ID - CAN_CHASSIS_ALL_ID, 
                                 CAN_3508_M4_ID - CAN_CHASSIS_ALL_ID,
                                 MecanumChassis::MECANUM_X_TYPE);
    
    // 设置云台角度获取回调（使用gimbal_task中的Yaw轴电机）
    chassis->setGimbalAngleCallback(getGimbalYawAngle);
    
    while (1) {
        // 获取双板通讯数据
        betweenTwoSTM_t* boardMsg = get_board_comm_rx_data();
        
        // 解析控制量
        fp32 vx_cmd = 0, vy_cmd = 0, w_cmd = 0;
        parseChassisControl(boardMsg, boardMsg->robotMode, vx_cmd, vy_cmd, w_cmd);
        
        // 设置目标速度
        chassis->setVelocity(vx_cmd, vy_cmd, w_cmd);
        
        // 更新控制
        if (boardMsg->robotMode == ROBOT_STATE_POWERLESS) {
            chassis->stop();
        } else {
            chassis->update_control();
        }
        
        
#ifdef WITH_REFEREE
        // TODO: 功率控制
        // chassis->applyPowerLimit(powerLimit, buffer);
#endif

#ifdef ZERO_CURRENT_SAFE_CHASSIS
        chassis->stop();
#else
        
#endif
        
        osDelay(CHASSIS_CONTROL_TIME_MS);
    }
}

#endif  // MINER_GIMBAL_CHASSIS
