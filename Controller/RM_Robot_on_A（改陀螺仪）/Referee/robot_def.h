#pragma once
#ifndef __ROBOT_DEF_H
#define __ROBOT_DEF_H

#pragma pack(1)

typedef enum
{
	SWITCH_CONTROL,
	COMPUTER_CONTROL
} ControlModel_e;

// 底盘模式设置
/**
 * @brief 
 *
 */ 
typedef enum
{
    CHASSIS_POWER_DOWN = 0,    // 电流零输入
    CHASSIS_ROTATE,            // 小陀螺模式
    CHASSIS_NORMAL,         // 不跟随，允许全向平移
    CHASSIS_FOLLOW, // 跟随模式，底盘叠加角度环控制
} ChassisModel_e;

// 云台模式设置
typedef enum
{
    GIMBAL_POWER_DOWN = 0, // 电流零输入
    GIMBAL_ACT,      // 云台陀螺仪反馈模式,反馈值为陀螺仪pitch,total_yaw_angle,底盘可以为小陀螺和跟随模式
	GIMBAL_
} GimbalModel_e;

typedef enum
{
    FRICTION_OFF = 0, // 摩擦轮关闭
    FRICTION_ON,      // 摩擦轮开启
} FrictionModel_e;

typedef enum
{
    LID_OPEN = 0, // 弹舱盖打开
    LID_CLOSE,    // 弹舱盖关闭
} LidModel_e;

typedef enum
{
	LOAD_STOP = 0,  // 停止发射
    LOAD_REVERSE,   // 反转
    LOAD_1_BULLET,  // 单发
    LOAD_3_BULLET,  // 三发
    LOAD_BURSTFIRE, // 连发
} LoaderModel_e;

typedef enum
{
	UI_KEEP,
	UI_REFRESH,
} ui_mode_e;

#pragma pack()

#endif
