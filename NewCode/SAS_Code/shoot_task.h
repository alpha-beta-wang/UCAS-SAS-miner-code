#ifndef SAS_SHOOT_H
#define SAS_SHOOT_H
#include "robot_config.h"
#include "struct_typedef.h"

#ifdef __cplusplus
extern "C" {
#endif

//*************任务设置
#define SHOOT_TASK_INIT_TIME 500
#define SHOOT_CTRL_TIME 5
#ifdef INFANTRY
#    define TRIGGER_MOTOR_SPEED_PID_KP 4.0f
#    define TRIGGER_MOTOR_SPEED_PID_KI 0.5f
#    define TRIGGER_MOTOR_SPEED_PID_KD 0.0f
#    define FRIC_MOTOR_SPEED_PID_KP 3.0f
#    define FRIC_MOTOR_SPEED_PID_KI 0.2f
#    define FRIC_MOTOR_SPEED_PID_KD -1.0f
#    define FRIC_FILTER 1.0f
#endif
#ifdef HERO
#    define TRIGGER_MOTOR_SPEED_PID_KP 600.0f
#    define TRIGGER_MOTOR_SPEED_PID_KI 1.5f
#    define TRIGGER_MOTOR_SPEED_PID_KD 0.5f
#    define FRIC_MOTOR_SPEED_PID_KP 5.0f
#    define FRIC_MOTOR_SPEED_PID_KI 0.2f
#    define FRIC_MOTOR_SPEED_PID_KD 0.0f
#    define FRIC_FILTER 1.0f
#endif
#ifdef SENTRY
#    define TRIGGER_MOTOR_SPEED_PID_KP 10.0f
#    define TRIGGER_MOTOR_SPEED_PID_KI 0.5f
#    define TRIGGER_MOTOR_SPEED_PID_KD 0.0f
#    define FRIC_MOTOR_SPEED_PID_KP 40.0f
#    define FRIC_MOTOR_SPEED_PID_KI 0.2f
#    define FRIC_MOTOR_SPEED_PID_KD -1.0f
#    define M2006_SWITCH_MOTOR_SPEED_PID_KP 20.0f
#    define M2006_SWITCH_MOTOR_SPEED_PID_KI 0.0f
#    define M2006_SWITCH_MOTOR_SPEED_PID_KD -1.0f
#    define FRIC_FILTER 1.0f
#endif

#define MAX_MOTOR_CAN_CURRENT 16000.0f  // 电机通过CAN总线通信时允许的最大电流值
#define M3508_MOTOR_SPEED_PID_MAX_OUT MAX_MOTOR_CAN_CURRENT
#define M3508_MOTOR_SPEED_PID_MAX_IOUT 2000.0f  // M3508电机速度PID控制器 的 积分项（I项）的最大输出值

#define MAX_MOTOR_CAN_CURRENT_M2006 10000.0f
#define M2006_MOTOR_SPEED_PID_MAX_OUT MAX_MOTOR_CAN_CURRENT_M2006
#define M2006_MOTOR_SPEED_PID_MAX_IOUT 2000.0f
#ifdef INFANTRY
#    define TRIGGER_ROUNDS_FOR_A_BULLET_A 3
#    define TRIGGER_ROUNDS_FOR_A_BULLET_B 4
#endif
#ifdef HERO
#    define TRIGGER_ROUNDS_FOR_A_BULLET_A 5
#    define TRIGGER_ROUNDS_FOR_A_BULLET_B 7
#endif
#ifdef SENTRY
#    define TRIGGER_ROUNDS_FOR_A_BULLET_A 4
#    define TRIGGER_ROUNDS_FOR_A_BULLET_B 5
#endif
//**********************卡弹相关***********************//
#ifdef INFANTRY
#    define STUCK_TIME_LIMIT 800    // 当在发射一发的模式中持续一段时间不退出后，进入卡弹解决模式  //500
#    define SOLVING_TIME_LIMIT 800  // 在尝试卡弹解决模式中停留的时间。 //300

#endif

#ifdef HERO
#    define STUCK_TIME_LIMIT 5000    // 当在发射一发的模式中持续一段时间不退出后，进入卡弹解决模式  //500
#    define SOLVING_TIME_LIMIT 1000  // 在尝试卡弹解决模式中停留的时间。 //300

#endif

#ifdef SENTRY
#    define STUCK_TIME_LIMIT 800     // 当在发射一发的模式中持续一段时间不退出后，进入卡弹解决模式  //500
#    define SOLVING_TIME_LIMIT 1000  // 在尝试卡弹解决模式中停留的时间。 //300

#endif

/********************单发圈数控制相关*******************/
#define TRIGGER_RANGE 0.25f
#ifdef INFANTRY
#    define TRIGGER_ROUNDS 3.6f  // 触发电机转动3.6圈一发

#endif
#ifdef HERO
#    define TRIGGER_ROUNDS 6.045f  // 6.045圈一发

#endif
#ifdef SENTRY
#    define TRIGGER_ROUNDS 4.5f
#    define SWITCH_MOTOR_MAX_SPEED 5000.0f  // 换枪管电机最大速度
#    define SWITCH_MOTOR_SPEED_DEADLINE 50.0f
#    define SWITCH_MOTOR_DECT_DELAY_TIME 400  // 换枪管电机速度检测延迟时间

#endif

#define WITHOUT_HEAT_DETECT 2     // 前几发不做已发射判断控制
#define TRIGGER_STOP_TO_MULTI 10  // 拨弹轮低于这个速度才会继续发射

#define deadband_limit(input, output, dealine)             \
    {                                                      \
        if ((input) > (dealine) || (input) < -(dealine)) { \
            (output) = (input);                            \
        } else {                                           \
            (output) = 0;                                  \
        }                                                  \
    }

uint8_t ui_get_fric_state(void);
void shoot_task(void const *pvParameters);
void shoot_trigger_monitor(void const *pvParameters);

const int16_t *get_trigger_current_p(void);
static uint8_t whether_nowSwitchSpeed_is_zero(void);

#ifdef __cplusplus
}
#endif

#endif  // SAS_SHOOT_H
