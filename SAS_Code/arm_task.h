#ifndef SAS_ARM_H
#define SAS_ARM_H

// C++ headers (须用#ifdef __cplusplus保护，避免C文件包含导致编译报错
#ifdef __cplusplus
#include "sasml_bridge.h"  // 使用桥接头文件包含SASML库，避免与components/controller/pid.h冲突
#include "motor_damiao.h"
#include "motor_dji.h"
#include "arm_math.h"
#include "filter.h"
#include <math.h>
#include <stdio.h>
#endif

// C兼容头文件
#include "service_can.h"
#include "board_communication.h"
#include "robot_config.h"
#include "robot_total_mode_task.h"
#include "detect_task.h"
#include "main.h"
#include "remote_control.h"
#include "user_lib.h"
#include "struct_typedef.h"
#include "arm_ik.h"
#include "referee.h"
#include "debug_config.h"
#include "INS_task.h"
#include "usart_communicate.h"
#include "OLED.h"
#include "bsp_led.h"
#include "bsp_laser.h"
#include "cmsis_os.h"
// #include "serial_arm.h"

#define M_PI_2 1.57079632679489661923 // pi/2
#define M_PI 3.14159265358979323846   // pi

// #define ARM_MOTOR_CAN_TX_ID_BAIS 0x10 // 代码中对机械臂电机的ID编号依次为1-6，实际发送can消息时需加该偏移量转换为实际id

#define ARM_TASK_INIT_TIME 5000
#define ARM_TASK_CTRL_TIME 2
#define ARM_TASK_CTRL_PERIOD_S ((fp32)ARM_TASK_CTRL_TIME / 1000.0f)
#define ARM_MOTOR_INIT_MAX_RETRY 5

// MIT模式外部积分补偿配置
// - DEAD_BAND: 误差小于该值时不积分（单位：rad）
// - LEAK_RATE: 泄放系数（单位：1/s），用于在死区/饱和时让积分缓慢回零；0表示不泄放
#define ARM_MIT_INT_DEADBAND_RAD 0.005f
#define ARM_MIT_INT_LEAK_RATE 0.2f

// 夹爪力控参数（单位：N·m
// 关闭阶段先用较大力矩，检测到位后切到保持力矩
#define GRIPPER_OPEN_TORQUE_HIGH 0.2f
#define GRIPPER_OPEN_TORQUE_HOLD 0.02f
#define GRIPPER_CLOSE_TORQUE_HIGH 0.6f
#define GRIPPER_CLOSE_TORQUE_HOLD 0.05f
// 夹爪力矩斜坡（单位：N·m/s
#define GRIPPER_TORQUE_RAMP_RATE 30.0f
// 夹爪到位判断（速度阈值 + 连续计数
#define GRIPPER_STALL_VEL_RAD_S 0.05f
#define GRIPPER_STALL_COUNT 30

// 机械臂电机限速
#define DM4310_MOTOR_SPD_MAX 2.0f
#define DM8009_MOTOR_SPD_MAX 0.5f
#define DM10010_MOTOR_SPD_MAX 0.5f

// 机械臂电机控制参数
#define ARM_KP_MIN 0.0f // 机械臂KP KD限制，用于MIT模式的转换函数，数值来源于官方手册
#define ARM_KP_MAX 500.0f
#define ARM_KD_MIN 0.0f
#define ARM_KD_MAX 5.0f

#define DM4310_MOTOR_PMAX 12.5f
#define DM8009_MOTOR_PMAX 12.5f
#define DM10010_MOTOR_PMAX 12.5f

#define DM4310_MOTOR_VMAX 30.0f
#define DM8009_MOTOR_VMAX 45.0f
#define DM10010_MOTOR_VMAX 20.0f

#define DM4310_MOTOR_TMAX 10.0f
#define DM8009_MOTOR_TMAX 54.0f
#define DM10010_MOTOR_TMAX 200.0f

#define DM4310_MOTOR_MIT_KP 2.0f
#define DM4310_MOTOR_MIT_KD 0.5f
#define DM4310_MOTOR_MIT_KI 1.0f
#define DM4310_MOTOR_MIT_INT_LIMIT DM4310_MOTOR_TMAX
#define DM8009_MOTOR_MIT_KP 15.0f
#define DM8009_MOTOR_MIT_KD 1.0f
#define DM8009_MOTOR_MIT_KI 1.0f
#define DM8009_MOTOR_MIT_INT_LIMIT DM8009_MOTOR_TMAX
#define DM10010_MOTOR_MIT_KP 55.0f
#define DM10010_MOTOR_MIT_KD 10.0f
#define DM10010_MOTOR_MIT_KI 15.0f
#define DM10010_MOTOR_MIT_INT_LIMIT DM10010_MOTOR_TMAX

// 铰链电机控制参数
#define M3508_HINGE_ARM_MOTOR_SPEED_PID_KP 80.0f
#define M3508_HINGE_ARM_MOTOR_SPEED_PID_KI 300.0f
#define M3508_HINGE_ARM_MOTOR_SPEED_PID_KD 0.8f
#define HINGE_VOLT_MAX_OUT 20000.0f
#define HINGE_VOLT_MAX_IOUT 5000.0f

#define HINGE_MOTOR_SPEED_DEADLINE 3.0f
#define HINGE_ECD_EDGE 700
#define HINGE_SET_POS 20

// 机械臂尺寸/mm
#define ARM_R1 122.0f
#define ARM_R2 325.0f
#define ARM_R3 240.0f
#define ARM_R4 66.0f
#define ARM_R5 103.25f
#define ARM_H 17.3f

#define TRANSLATION_DELTA_MAX_RC 0.2f  // 在2ms内最大平移改变量(遥控器控制)
#define ORIENTATION_DELTA_MAX_RC 0.08f // 在2ms内最大朝向角度改变量(遥控器控制)
#define HINGE_ARM_SPD_MAX_RC 10.0f
#define TRANSLATION_RC_SEN (TRANSLATION_DELTA_MAX_RC / RC_CH_MAX)
#define ORIENTATION_RC_SEN (ORIENTATION_DELTA_MAX_RC / RC_CH_MAX)
#define HINGE_ARM_RC_SEN (HINGE_ARM_SPD_MAX_RC / RC_CH_MAX)

#define TRANSLATION_DELTA_MAX_KEY 0.5f  // 在2ms内最大平移改变量(键鼠控制
#define ORIENTATION_DELTA_MAX_KEY 0.25f // 在2ms内最大朝向角度改变量(键鼠控制
#define PRESS_LONG_TIME 1000            // 长时间保持
#define GRIPPER_LONG_PRESS_TICKS (GRIPPER_LONG_PRESS_MS / ARM_TASK_CTRL_TIME) // 夹爪长按判定周期数
#define LASER_CTRL_TIME ARM_TASK_CTRL_TIME

#define HINGE_ARM_DELTA_MAX_KEY 10.0f // 在5ms内最大改变量（键鼠控制

#define MAP_PARA 1.0 // 暂无用
#define MOTOR_1_MAX_LIMIT_ANGLE (0.52 * MAP_PARA)
#define MOTOR_1_MIN_LIMIT_ANGLE (-0.77 * MAP_PARA)
#define MOTOR_2_MAX_LIMIT_ANGLE (0.06 * MAP_PARA)
#define MOTOR_2_MIN_LIMIT_ANGLE (-1.8 * MAP_PARA)
#define MOTOR_3_MAX_LIMIT_ANGLE (2.65 * MAP_PARA)
#define MOTOR_3_MIN_LIMIT_ANGLE (-2.2 * MAP_PARA)
#define MOTOR_4_MAX_LIMIT_ANGLE (2.65 * MAP_PARA)
#define MOTOR_4_MIN_LIMIT_ANGLE (-1.68 * MAP_PARA)
#define MOTOR_5_MAX_LIMIT_ANGLE (0.96 * MAP_PARA)
#define MOTOR_5_MIN_LIMIT_ANGLE (-3.85 * MAP_PARA)
#define MOTOR_6_MAX_LIMIT_ANGLE (3.43 * MAP_PARA)
#define MOTOR_6_MIN_LIMIT_ANGLE (-0.36 * MAP_PARA)

#define SUCTION_MAX_X 1000.0f
#define SUCTION_MIN_X -1000.0f
#define SUCTION_MAX_Y 1000.0f
#define SUCTION_MIN_Y -1000.0f
#define SUCTION_MAX_Z 1000.0f
#define SUCTION_MIN_Z -1000.0f

#define MINE_STO_POS_1 1
#define MINE_STO_POS_2 2
#define MINE_STO_MODE_STORE 1
#define MINE_STO_MODE_FETCH 0

/**
 * @brief 机械臂控制模式enum
 */
typedef enum
{
    DIRECTION,   ///< 方位控制模式，控制末端执行器的位置
    ORIENTATION, ///< 朝向控制模式，控制末端执行器的姿态
    STORE_TEM,   ///< 正在执行放矿动作
    STORE,       ///< 完成放矿
    FETCH,       ///< 取矿模式
    HINGE,       ///< 铰链控制模式
    ARM_NULL,    ///< 机械臂空闲/无操作模式
} arm_mode;

/** @brief 机械臂演示状态机 */
typedef enum
{
    ARM_DEMO_IDLE = 0,        ///< 空闲，等待触发
    ARM_DEMO_HINGE_UP,        ///< 铰链上升
    ARM_DEMO_JOINTS_FORWARD,  ///< 1~6号关节正向微动
    ARM_DEMO_JOINTS_BACKWARD, ///< 1~6号关节反向微动（来回）
    ARM_DEMO_GRIPPER_OPEN,    ///< 夹爪张开
    ARM_DEMO_GRIPPER_CLOSE,   ///< 夹爪闭合
    ARM_DEMO_HINGE_DOWN,      ///< 铰链下降
    ARM_DEMO_DONE             ///< 演示完成，等待复位
} arm_demo_state_t;

typedef struct
{
    float data[4][4];
} Matrix4x4;

// 铰链电机（M3508）控制结构体
// typedef struct
// {
//     uint16_t ecd;        ///< 电机编码器值
//     int16_t nowSpeed;    ///< 当前转速 (rpm)
//     int16_t wantedSpeed; ///< 期望转速 (rpm)
//     int16_t giveVolt;    ///< 给定电压
//     int16_t revolutions; ///< 电机旋转圈数

//     uint8_t zeroCurrentMark; ///< 电流清零标志
//     uint8_t isInit;          ///< 初始化完成标志

//     pid_type_def spdPID; ///< 速度环PID控制器。输入转速rpm, 输出GM3508电压 int16
// } hingeMotorCtrl_t;

#define limit_angle(input, output, min, max) \
    {                                        \
        if ((input) > (max))                 \
        {                                    \
            (output) = (max);                \
        }                                    \
        else if ((input) < (min))            \
        {                                    \
            (output) = (min);                \
        }                                    \
        else                                 \
        {                                    \
            (output) = (input);              \
        }                                    \
    }

#define limit_position(input, output, min, max, delta) \
    {                                                  \
        if ((input) > (max))                           \
        {                                              \
            (output) = (max);                          \
            (delta) = 0.0;                             \
        }                                              \
        else if ((input) < (min))                      \
        {                                              \
            (output) = (min);                          \
            (delta) = 0.0;                             \
        }                                              \
        else                                           \
        {                                              \
            (output) = (input);                        \
        }                                              \
    }

#define rc_deadband_limit(input, output, dealine)        \
    {                                                    \
        if ((input) > (dealine) || (input) < -(dealine)) \
        {                                                \
            (output) = (input);                          \
        }                                                \
        else                                             \
        {                                                \
            (output) = 0;                                \
        }                                                \
    }

/**
 * @brief          死区限制宏，过滤控制噪声
 * @param[in]      input: 输入值
 * @param[out]     output: 输出值
 * @param[in]      dealine: 死区阈值
 * @note           如果输入值的绝对值小于死区阈值，则输出为0，否则输出等于输入
 */
#define deadband_limit(input, output, dealine)           \
    {                                                    \
        if ((input) > (dealine) || (input) < -(dealine)) \
        {                                                \
            (output) = (input);                          \
        }                                                \
        else                                             \
        {                                                \
            (output) = 0;                                \
        }                                                \
    }

#ifdef __cplusplus
extern "C" {
#endif

void arm_task(void const *pvParameters);

Matrix4x4 joint_transform(float theta, float d, float a, float alpha);

Matrix4x4 matrix_mult(Matrix4x4 a, Matrix4x4 b);

// Pose fkine(float value[7]);

#ifdef __cplusplus
}
#endif

#endif // SAS_ARM_H
