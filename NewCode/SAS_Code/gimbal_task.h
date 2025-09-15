#ifndef SAS_GIMBAL_H
#define SAS_GIMBAL_H

#include "CAN_receive.h"
#include "INS_task.h"
#include "NUC_communicate.h"
#include "OLED.h"
#include "arm_math.h"
#include "bsp_led.h"
#include "cmsis_os.h"
#include "detect_task.h"
#include "main.h"
#include "pid.h"
#include "remote_control.h"
#include "robot_config.h"
#include "robot_total_mode_task.h"
#include "user_lib.h"
#include "struct_typedef.h"
#include "referee.h"
#include "shoot_task.h"
#include "debug_config.h"
#include "SerialEncoderCP.h"
#include "robot_config.h"
#include "arm_task.h"

#define GIMBAL_TASK_INIT_TIME 2000
#define GIMBAL_TASK_CTRL_TIME 2

#define MAX_MOTOR_CAN_CURRENT 16000.0f

#define SAFE_AUTO_SHIFT_TIME 1500 // 自动模式时，当装甲板丢失时，使用手动控制，但不清空操作手鼠标偏移量。当重新从手动进入自动模式模式时，操作手可能因为来不及反应,导致偏移量破坏。因此设计安全时间，当重新进入时，有一段时间无视操作手新增偏移量。这段时间为SAFE_AUTO_SHIFT_TIME 单位ms

#ifdef INFANTRY
#define PITCH_TEST_RAD_MIN (-0.20f)
#define PITCH_TEST_RAD_MAX (0.40f)  // 0.26
#endif

#ifdef HERO
#define PITCH_TEST_RAD_MIN (-0.40f)
#define PITCH_TEST_RAD_MAX (0.68f)
#endif

#ifdef SENTRY
#define PITCH_TEST_RAD_MIN (-0.3f) //待测试
#define PITCH_TEST_RAD_MAX (0.3f)
#endif

#ifdef MINER_GIMBAL_CHASSIS
#define PITCH_LIMIT_RAD_MIN (-1.0f)
#define PITCH_LIMIT_RAD_MAX (0.8f)
#define YAW_LIMIT_RAD_MIN (-1.57f)
#define YAW_LIMIT_RAD_MAX (1.57f)
#endif

/**********************PID控制参数********************/
#ifdef INFANTRY
// 输入角度 rad ，输出角速度rad/s 的PID系数
#define PITCH_AGL_KP 20.0f
#define PITCH_AGL_KI 0.0f
#define PITCH_AGL_KD 0.0f
#define PITCH_AGL_SPD_MAX_OUT (100.0f)
#define PITCH_AGL_SPD_MAX_IOUT (0.7f)

// 输入角速度 rad/s 、输出电压 int16_t 的PID系数
#define PITCH_SPD_KP 5500.0f // 8000.0f
#define PITCH_SPD_KI 0.0f
#define PITCH_SPD_KD 0.0f
#define PITCH_VOLT_MAX_OUT 20000.0f
#define PITCH_VOLT_MAX_IOUT 5000.0f

#define YAW_AGL_KP 20.0f
#define YAW_AGL_KI 0.0f
#define YAW_AGL_KD 0.0f
#define YAW_AGL_SPD_MAX_OUT (1000.0f)
#define YAW_AGL_SPD_MAX_IOUT (0.7f)

#define YAW_SPD_KP 5000.0f //10000.0
#define YAW_SPD_KI 0.0f
#define YAW_SPD_KD 0.0f
#define YAW_VOLT_MAX_OUT 14000.0f
#define YAW_VOLT_MAX_IOUT 5000.0f
#endif

#ifdef HERO
#define PITCH_AGL_KP 50.0f
#define PITCH_AGL_KI 0.0f
#define PITCH_AGL_KD 0.0f
#define PITCH_AGL_SPD_MAX_OUT (200.0f)
#define PITCH_AGL_SPD_MAX_IOUT (0.7f)

#define PITCH_SPD_KP 4000.0f
#define PITCH_SPD_KI 0.0f
#define PITCH_SPD_KD 0.0f
#define PITCH_VOLT_MAX_OUT 20000.0f
#define PITCH_VOLT_MAX_IOUT 5000.0f

#define YAW_AGL_KP 25.0f
#define YAW_AGL_KI 0.0f
#define YAW_AGL_KD 0.0f
#define YAW_AGL_SPD_MAX_OUT (1000.0f)
#define YAW_AGL_SPD_MAX_IOUT (0.7f)

#define YAW_SPD_KP 4500.0f
#define YAW_SPD_KI 0.0f
#define YAW_SPD_KD 0.0f
#define YAW_VOLT_MAX_OUT 11000.0f
#define YAW_VOLT_MAX_IOUT 5000.0f
#endif

#ifdef SENTRY //待测试
#define PITCH_AGL_KP 40.0f
#define PITCH_AGL_KI 0.0f
#define PITCH_AGL_KD 0.0f
#define PITCH_AGL_SPD_MAX_OUT (40.0f)
#define PITCH_AGL_SPD_MAX_IOUT (0.7f)

#define PITCH_SPD_KP 4000.0f
#define PITCH_SPD_KI 0.0f
#define PITCH_SPD_KD 0.0f
#define PITCH_VOLT_MAX_OUT 20000.0f
#define PITCH_VOLT_MAX_IOUT 40.0f

#define YAW_AGL_KP 13.0f
#define YAW_AGL_KI 0.0f
#define YAW_AGL_KD 0.0f
#define YAW_AGL_SPD_MAX_OUT (80.0f)
#define YAW_AGL_SPD_MAX_IOUT (0.7f)

#define YAW_SPD_KP 18000.0f
#define YAW_SPD_KI 0.0f
#define YAW_SPD_KD 0.0f
#define YAW_VOLT_MAX_OUT 20000.0f
#define YAW_VOLT_MAX_IOUT 5000.0f
#endif

#ifdef MINER_GIMBAL_CHASSIS //待测试
#define PITCH_AGL_KP 80.0f
#define PITCH_AGL_KI 0.0f
#define PITCH_AGL_KD 0.0f
#define PITCH_AGL_SPD_MAX_OUT (40.0f)
#define PITCH_AGL_SPD_MAX_IOUT (0.7f)

#define PITCH_SPD_KP 5000.0f
#define PITCH_SPD_KI 0.0f
#define PITCH_SPD_KD 0.0f
#define PITCH_VOLT_MAX_OUT 20000.0f
#define PITCH_VOLT_MAX_IOUT 40.0f

#define YAW_AGL_KP 40.0f
#define YAW_AGL_KI 0.0f
#define YAW_AGL_KD 0.0f
#define YAW_AGL_SPD_MAX_OUT (80.0f)
#define YAW_AGL_SPD_MAX_IOUT (0.7f)

#define YAW_SPD_KP 2000.0f
#define YAW_SPD_KI 0.0f
#define YAW_SPD_KD 0.0f
#define YAW_VOLT_MAX_OUT 20000.0f
#define YAW_VOLT_MAX_IOUT 5000.0f
#endif

#ifdef MINER_GIMBAL_CHASSIS
#define GIMBAL_HINGE_SET_POS 50

#define DM4310_MOTOR_SPD_MAX 4.0f

#define HINGE_SPD_MAX_RC 900.0f
#define HINGE_RC_SEN (HINGE_SPD_MAX_RC / RC_CH_MAX)

#define HINGE_DELTA_MAX_KEY 500.0f  // 在5ms内最大改变量（键鼠控制） 待测

#define M3508_HINGE_MOTOR_SPEED_PID_KP 4.0f
#define M3508_HINGE_MOTOR_SPEED_PID_KI 0.0f
#define M3508_HINGE_MOTOR_SPEED_PID_KD 0.5f

#else
#define M3508_HINGE_MOTOR_SPEED_PID_KP 20.0f
#define M3508_HINGE_MOTOR_SPEED_PID_KI 0.0f
#define M3508_HINGE_MOTOR_SPEED_PID_KD 0.5f

#endif

#define PID_DEATH_AREA 0.005 //防止I不断累积

#ifdef SENTRY
#define GIMBAL_AUTO_SPIN_SPEED (1.0f)
#endif

#define limit_angle(input, output, min, max)             \
{                                                        \
    if ((input) > (max))                                 \
    {                                                    \
        (output) = (max);                                \
    }                                                    \
    else if ((input) < (min))                            \
    {                                                    \
        (output) = (min);                                \
    }                                                    \
    else                                                 \
    {                                                    \
        (output) = (input);                              \
    }                                                    \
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

#define betweenTwoSTMMessage_deadband_limit(input, output, dealine)        \
    {                                                                      \
        if ((input) > (dealine) || (input) < -(dealine))                   \
        {                                                                  \
            (output) = (input);                                            \
        }                                                                  \
        else                                                               \
        {                                                                  \
            (output) = 0;                                                  \
        }                                                                  \
    }

    #define deadband_limit(input, output, dealine)          \
        {                                                      \
            if ((input) > (dealine) || (input) < -(dealine)) { \
                (output) = (input);                            \
            } else {                                           \
                (output) = 0;                                  \
            }                                                  \
        }
    

#define range_limit_inside(toBeLimited, range) \
    {                                          \
        if ((toBeLimited) > (range))           \
        {                                      \
            (toBeLimited) = (range);           \
        }                                      \
        else if ((toBeLimited) < -(range))     \
        {                                      \
            (toBeLimited) = -(range);          \
        }                                      \
    }

void gimbal_with_IMU_task(void const *pvParameters);
#ifdef OLED_GIMBAL_WITH_IMU
void oled_gimbal_with_imu(void);
#endif

#endif
