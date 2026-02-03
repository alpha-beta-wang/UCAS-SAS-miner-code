#ifndef SAS_CHASSIS_TASK_H
#define SAS_CHASSIS_TASK_H

// C++ headers (须在 extern "C" 之前，用#ifdef __cplusplus保护
#ifdef __cplusplus
#include "arm_math.h"
#include "gimbal_task.h"  // 为了访问gimbalYawMotor
#include "motor_dji.h"     // 只声明电机类，控制器在.cpp中包含
#endif

#include "board_communication.h"
#include "service_can.h"

// C headers
#include "bsp_laser.h"
#include "cmsis_os.h"
#include "INS_task.h"
#include "NUC_communicate.h"
#include "OLED.h"
#include "SerialEncoderCP.h"
#include "detect_task.h"
#include "referee.h"
#include "remote_control.h"
#include "robot_config.h"
#include "robot_total_mode_task.h"
#include "user_lib.h"

#ifdef __cplusplus
extern "C" {
#endif

// 预先测量的云台在中心时的yawECD。在机器人重新安装云台后，可能导致ECD和这个不一样

#define CHASSIS_TASK_INIT_TIME 500  // 电机初始化时间
#define CHASSIS_CONTROL_TIME_MS 5   // 每5ms执行一次任务

#define abss(input, output)      \
    {                            \
        if ((input) >= 0)        \
            (output) = (input);  \
        else                     \
            (output) = -(input); \
    }
#define rc_deadband_limit(input, output, dealine)          \
    {                                                      \
        if ((input) > (dealine) || (input) < -(dealine)) { \
            (output) = (input);                            \
        } else {                                           \
            (output) = 0;                                  \
        }                                                  \
    }
#define betweenTwoSTMMessage_deadband_limit(input, output, dealine) \
    {                                                               \
        if ((input) > (dealine) || (input) < -(dealine)) {          \
            (output) = (input);                                     \
        } else {                                                    \
            (output) = 0;                                           \
        }                                                           \
    }
#define range_limit_inside(toBeLimited, range) \
    {                                          \
        if ((toBeLimited) > (range)) {         \
            (toBeLimited) = (range);           \
        } else if ((toBeLimited) < -(range)) { \
            (toBeLimited) = -(range);          \
        }                                      \
    }
/**********************PID控制参数********************/
// 底盘电机速度环PID

#ifdef MINER_GIMBAL_CHASSIS
#    define M3508_MOTOR_SPEED_PID_KP 150.0f
#    define M3508_MOTOR_SPEED_PID_KI 0.0f
#    define M3508_MOTOR_SPEED_PID_KD 0.0f
#    define M3508_MOTOR_SPEED_PID_MAX_OUT 15000.0f
#    define M3508_MOTOR_SPEED_PID_MAX_IOUT 2000.0f
#endif

/******************数字滤波所需常量****************/
// 系数和控制方法来自官方步兵
#define CHASSIS_ACCEL_SPEED_NUM 150.1666f
#define CHASSIS_ACCEL_W_NUM 150.66f

//******************功率控制相关常量***********************//   // 2.3
#define FULL_BUFFER 60.0f       // 最大缓冲能量
#define DANGEROUS_BUFFER 20.0f  // 危险缓冲能量，绝对不能让缓冲能量低于这个值

#define CURRENT_TO_DATA 819.2f  // 每A电流对应发送的数据。物理的安培对应的CAN数据
#define VOLTAGE 24.0f           // 供电电压为24V

#define COMMUNICATING_PERIOD_S 0.1f  // 与裁判系统的通讯周期。单位为s


void chassis_task(void const *pvParameters);

#ifdef __cplusplus
}
#endif

#endif  // SAS_CHASSIS_TASK_H
