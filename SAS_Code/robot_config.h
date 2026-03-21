#ifndef _ROBOT_CONFIG_H
#define _ROBOT_CONFIG_H
#include "arm_math.h"
#include "remote_control.h"

/******************机器人设置*********************/
#define MINER

#ifdef MINER
// =====================================================================
// 烧上 C 板（机械臂）时：注释 MINER_GIMBAL_CHASSIS，取消注释 MINER_ARM
// 烧下 C 板（底盘、云台）时：取消注释 MINER_GIMBAL_CHASSIS，注释 MINER_ARM
// 两者互斥，不可同时开启！
// =====================================================================

// #    define MINER_ARM          // ← 上 c 板
#    define MINER_GIMBAL_CHASSIS  // ← 下 c 板

#    ifdef MINER_GIMBAL_CHASSIS
#       define GIMBAL_ERR_AUTO_CLEAR  // 开启此宏进行云台 yaw pitch 电机错误自动清除 （日常调试不开启，仅赛场强制清除错误码保证不出错
#    endif

#    ifdef MINER_ARM
// #        define RC_OFFLINE_PROTECT  // 遥控器掉线保护开关（开启此宏，检测到遥控器掉线和数据错误后会清零遥控器通道并重启 dma
#        define MINER_ARM_1_TO_6_USE_POS_VEL  // 开启此宏机械臂 1-6 号（关节）电机使用位置速度模式，否则使用 mit 模式
#        define MINER_ARM_ERR_AUTO_CLEAR  // 开启此宏进行机械臂电机错误自动清除 （日常调试不开启，仅赛场强制清除错误码保证不出错
// #        define ARM_WITH_NUC // 开启此宏使用位姿和力矩解算
#        define USE_ARM_CUSTOM_CONTROLLER // 开启此宏使用自定义控制器，注释此宏切回遥控器/图传键鼠链路
#    endif
#endif

/******************App设置**************************/
// #define USE_CUSTOM_UI //自定义UI

#define USE_CAN  // 算法组CAN通信

// #define USE_POWER_CONTROLLER  // 功率控制

// #define USE_SUPER_CAPACITOR  // 超级电容模块

/******************常数设置**************************/
#define ECD_FULL_ROUND 8192                            // 一圈的ECD值。实际取值0-8191
#define RC_CH_MAX 671                                  // 遥控器通道最大值
#define M3508_K (3591.0f / 187.0f)                     // 3508减速比
#define ECD_TO_RAD (2.0f * PI / (fp32)ECD_FULL_ROUND)  // 电机ECD值转弧度
#define RPM_TO_RAD (2.0f * PI / 60.0f)                 // 电机速度转弧度每秒
/******************键位设置**************************/
#define CHASSIS_FORTH KEY_PRESSED_OFFSET_W          // 前进
#define CHASSIS_BACK KEY_PRESSED_OFFSET_S           // 后退
#define CHASSIS_RIGHT_MOVE KEY_PRESSED_OFFSET_D     // 右平移
#define CHASSIS_LEFT_MOVE KEY_PRESSED_OFFSET_A      // 左平移
#define CHASSIS_RIGHT_ROTATE KEY_PRESSED_OFFSET_E   // 右旋转
#define CHASSIS_LEFT_ROTATE KEY_PRESSED_OFFSET_Q    // 左旋转
#define ROBOT_STATE_TO_COMMON KEY_PRESSED_OFFSET_C  // 切换至普通车模式
#define USE_SUPPER_CAP KEY_PRESSED_OFFSET_CTRL      // 使用超级电容
// #define MINER_GIMBAL_CHASSIS_HINGE_MODE     KEY_PRESSED_OFFSET_B // 底盘机械臂铰链模式

#define HINGE_UP KEY_PRESSED_OFFSET_R    // 铰链上升
#define HINGE_DOWN KEY_PRESSED_OFFSET_B  // 铰链下降

#ifdef MINER_ARM
#    define CUSTOM_CONTROLLER_ARM_RX_TIMEOUT_MS 500u
#    define CUSTOM_CONTROLLER_ARM_RX_CONTENT_TIMEOUT_MS 100u
#    define CUSTOM_CONTROLLER_GRIPPER_CLOSE_SIGNAL 0xFFu
#    define CUSTOM_CONTROLLER_HINGE_UP_SIGNAL 0x01u
#    define CUSTOM_CONTROLLER_HINGE_DOWN_SIGNAL 0xFFu
#    define MINER_ARM_X_FORTH KEY_PRESSED_OFFSET_W    // 前进
#    define MINER_ARM_X_BACK KEY_PRESSED_OFFSET_S     // 后退
#    define MINER_ARM_Y_LEFT KEY_PRESSED_OFFSET_A     // 左平移
#    define MINER_ARM_Y_RIGHT KEY_PRESSED_OFFSET_D    // 右平移
#    define MINER_ARM_Z_UP KEY_PRESSED_OFFSET_E       // 上升
#    define MINER_ARM_Z_DOWN KEY_PRESSED_OFFSET_Q     // 下降
#    define MINER_ARM_FINE_CTRL KEY_PRESSED_OFFSET_SHIFT  // 精细控制（速度减半）
#    define MINER_ARM_DIR_MODE  KEY_PRESSED_OFFSET_F     // 切换到平移模式

#    define MINER_ARM_PITCH_UP KEY_PRESSED_OFFSET_W    // 俯仰向上
#    define MINER_ARM_PITCH_DOWN KEY_PRESSED_OFFSET_S  // 俯仰向下
#    define MINER_ARM_YAW_LEFT KEY_PRESSED_OFFSET_A    // 扭动向左
#    define MINER_ARM_YAW_RIGHT KEY_PRESSED_OFFSET_D   // 扭动向右
#    define MINER_ARM_ROLL_POS KEY_PRESSED_OFFSET_Q    // 滚转正向
#    define MINER_ARM_ROLL_NEG KEY_PRESSED_OFFSET_E    // 滚转负向
#    define MINER_ARM_ORI_MODE KEY_PRESSED_OFFSET_G    // 切换到姿态模式

// 夹爪长按控制（防误触）：持续按住达 GRIPPER_LONG_PRESS_MS 后生效
#    define MINER_GRIPPER_OPEN_KEY  KEY_PRESSED_OFFSET_Z  // 长按张开夹爪
#    define MINER_GRIPPER_CLOSE_KEY KEY_PRESSED_OFFSET_X  // 长按闭合夹爪
#    define GRIPPER_LONG_PRESS_MS   300u                  // 夹爪触发所需连续按住时长（ms）

// 机械臂铰链（臂模式下有效）
#    define MINER_ARM_HINGE_UP   KEY_PRESSED_OFFSET_R  // 机械臂铰链上升
#    define MINER_ARM_HINGE_DOWN KEY_PRESSED_OFFSET_C  // 机械臂铰链下降

#    define CHASSIS_OR_ARM KEY_PRESSED_OFFSET_V  // 底盘模式 ↔ 机械臂模式

#endif

/******************控制量设置*********************/
// 底盘控制量设置
#ifdef MINER_GIMBAL_CHASSIS
#    define CHASSIS_RX_ADD_RY 343.0f  // 横纵距离之和
#    define WHEEL_PERIMETER ((154.0f * PI) / 60)

#    define CHASSIS_MAX_SPEED 2000.0f        // 单位为mm/s
#    define CHASSIS_MAX_OMEGA 0.5f * PI      // 单位为rad/s
#    define CHASSIS_MAX_NUC_SPEED 2000.0f    // 单位为mm/s
#    define CHASSIS_MAX_NUC_OMEGA 0.5f * PI  // 单位为rad/s
#    define CHASSIS_WITH_SUPPER_CAP 2        // 使用超级电容时的增益倍数

#    define CHASSIS_KEYBOARD_SPEED 1500.0f    // 使用键盘时的速度
#    define CHASSIS_KEYBOARD_OMEGA 1.5f * PI  // 使用键盘时的速度

#    define CHASSIS_SPEED_RC -(CHASSIS_MAX_SPEED / RC_CH_MAX)
#    define CHASSIS_OMEGA_RC -(CHASSIS_MAX_OMEGA / RC_CH_MAX)
#    define CHASSIS_SPEED_OFFICIAL_RC 0.8 * CHASSIS_MAX_SPEED / RC_CH_MAX
#    define CHASSIS_OMEGA_OFFICIAL_RC -(0.8 * CHASSIS_MAX_OMEGA / RC_CH_MAX)
#    define CHASSIS_RC_DEADLINE 10  // 低于这个值的摇杆读数一律为0

#endif

// 鼠标控制云台灵敏度设置
#ifdef MINER_GIMBAL_CHASSIS

#    define YAW_DELTA_MAX_RC 0.10f  // 在5ms内最大角度改变量(遥控器控制)
#    define PITCH_DELTA_MAX_RC 0.08f

#    define PITCH_DELTA_MAX_MOUSE 0.00001f
#    define YAW_DELTA_MAX_MOUSE 0.00035f
#    define YAW_RC_SEN (-YAW_DELTA_MAX_RC / RC_CH_MAX)
#    define PITCH_RC_SEN (-PITCH_DELTA_MAX_RC / RC_CH_MAX)
#    define YAW_OFFICIAL_RC_SEN (-1.5 * YAW_DELTA_MAX_RC / RC_CH_MAX)
#    define PITCH_OFFICIAL_RC_SEN (-1.5 * PITCH_DELTA_MAX_RC / RC_CH_MAX)
#    define YAW_MOUSE_SEN -YAW_DELTA_MAX_MOUSE
#    define PITCH_MOUSE_SEN -PITCH_DELTA_MAX_MOUSE

#    define YAW_MAX_SPEED 15.0f * PI
#endif

#define GIMBAL_RC_DEADLINE 10  // 低于这个值的摇杆读数一律为0

/******************遥控器通道设置*********************/
#define HANDLE_LEFT_LR 2   // 遥控器左边摇杆的左右方向  left right
#define HANDLE_LEFT_BF 3   // 遥控器左边摇杆的前后方向  back forth
#define HANDLE_RIGHT_LR 0  // 遥控器右边摇杆的左右方向  left right
#define HANDLE_RIGHT_BF 1  // 遥控器右边摇杆的前后方向  back forth
#define SWITCH_SA 5        // 遥控器两档乒乓开关 SA
#define SWITCH_SB 7        // 遥控器三档乒乓开关 SB
#define SWITCH_SC 6        // 遥控器三档乒乓开关 SC
#define SWITCH_SD 4        // 遥控器两档乒乓开关 SD

#define RC_CHASSIS_X HANDLE_LEFT_BF       // x轴移动
#define RC_CHASSIS_Y_OR_W HANDLE_LEFT_LR  // y轴平移或旋转
#define RC_GIMBAL_YAW HANDLE_RIGHT_LR     // 云台yaw轴
#define RC_GIMBAL_PITCH HANDLE_RIGHT_BF   // 云台pitch轴
#define RC_CHOOSE_Y_OR_W SWITCH_SA        // 选择底盘旋转或平移模式,兼顾哨兵上下云台选择
#define RC_CHOOSE_GUN SWITCH_SA           // 选择受控云台
#define RC_CONTROL_SHOOT SWITCH_SB        // 射击摇杆
#define RC_TOTAL_MODE SWITCH_SC           // 三挡模式开关
#define RC_POWERLESS SWITCH_SD            // 强制无力开关

// MINER
#define RC_CHASSIS_OR_ARM SWITCH_SA  // 选择移动机器人或机械臂
#define RC_ARM_MODE SWITCH_SB        // 机械臂模式
#define RC_GRIPPER SWITCH_SC           // 气泵开闭 小陀螺开气泵 无力关气泵

#endif
