#ifndef SAS_GIMBAL_H
#define SAS_GIMBAL_H

// C++ headers (须用#ifdef __cplusplus保护，避免C文件包含导致编译报错
#ifdef __cplusplus
#include <cstdlib>
#include <cmath>
#include "sasml_bridge.h"  // 使用桥接头文件包含SASML库，避免与components/controller/pid.h冲突
#include "motor_damiao.h"
#include "motor_dji.h"
#include "arm_math.h"
#endif

#include "service_can.h"
#include "board_communication.h"
#include "arm_task.h"
#include "bsp_led.h"
#include "cmsis_os.h"
#include "INS_task.h"
#include "usart_communicate.h"
#include "OLED.h"
#include "debug_config.h"
#include "detect_task.h"
#include "main.h"
#include "referee.h"
#include "remote_control.h"
#include "robot_config.h"
#include "robot_total_mode_task.h"
#include "struct_typedef.h"
#include "user_lib.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DELTA_GIMBAL_BOARD_INIT_TIME 23000
#define GIMBAL_TASK_INIT_TIME 2000
#define GIMBAL_TASK_CTRL_TIME 2

// 自动模式时，当装甲板丢失时，使用手动控制，但不清空操作手鼠标偏移量。
// 当重新从手动进入自动模式模式时，操作手可能因为来不及反应,导致偏移量破坏。
// 因此设计安全时间，当重新进入时，有一段时间无视操作手新增偏移量。
// 这段时间为SAFE_AUTO_SHIFT_TIME 单位ms
#define SAFE_AUTO_SHIFT_TIME 1500

#    define PITCH_LIMIT_RAD_MIN (-1.0f)
#    define PITCH_LIMIT_RAD_MAX (0.8f)
#    define YAW_LIMIT_RAD_MIN (-1.57f)
#    define YAW_LIMIT_RAD_MAX (1.57f)

/**********************控制参数********************/
#    define GIMBAL_HINGE_SET_POS 10

#    define DM4310_MOTOR_SPD_MAX 4.0f

#    define HINGE_SPD_MAX_RC 10.0f
#    define HINGE_RC_SEN (HINGE_SPD_MAX_RC / RC_CH_MAX)

#    define HINGE_DELTA_MAX_KEY 500.0f  // 在5ms内最大改变量（键鼠控制） 待测

// 铰链初始化参数
#    define GIMBAL_HINGE_INIT_WAIT_TICKS 80
#    define GIMBAL_HINGE_INIT_STOP_TICKS 10
#    define GIMBAL_HINGE_INIT_POS_TOL 2.0f

#    define M3508_HINGE_MOTOR_SPEED_PID_KP 120.0f
#    define M3508_HINGE_MOTOR_SPEED_PID_KI 100.0f
#    define M3508_HINGE_MOTOR_SPEED_PID_KD 0.5f

#define PID_DEATH_AREA 0.005  // 防止I不断累积

#define limit_angle(input, output, min, max) \
    {                                        \
        if ((input) > (max)) {               \
            (output) = (max);                \
        } else if ((input) < (min)) {        \
            (output) = (min);                \
        } else {                             \
            (output) = (input);              \
        }                                    \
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

#define deadband_limit(input, output, dealine)             \
    {                                                      \
        if ((input) > (dealine) || (input) < -(dealine)) { \
            (output) = (input);                            \
        } else {                                           \
            (output) = 0;                                  \
        }                                                  \
    }

#define range_limit_inside(toBeLimited, range) \
    {                                          \
        if ((toBeLimited) > (range)) {         \
            (toBeLimited) = (range);           \
        } else if ((toBeLimited) < -(range)) { \
            (toBeLimited) = -(range);          \
        }                                      \
    }

void gimbal_with_IMU_task(void const *pvParameters);
#ifdef OLED_GIMBAL_WITH_IMU
void oled_gimbal_with_imu(void);
#endif

#if defined(OLED_NUC_DECODED) && defined(MINER_GIMBAL_CHASSIS)
#ifdef __cplusplus
extern "C" {
#endif
void oled_nuc_decoded(void);
#ifdef __cplusplus
}
#endif
#endif

#ifdef __cplusplus
}
#endif

#endif  // SAS_GIMBAL_H
