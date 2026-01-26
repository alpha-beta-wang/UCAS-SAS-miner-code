/**
 ********************************************************************************
 * Copyright (c) 2026 - ~, UCAS-SAS
 * @file motor_def.h
 * @author Asphr (zhuzhenyan23@mails.ucas.ac.cn)
 * @brief  电机库宏定义
 *      -# 如果您修改了此文件，请确保您的代码没有任何bug，更新版本号，写下您的名字和日期。
 * @date Jan 24, 2026
 * @version 1.0
 ********************************************************************************
 */
#pragma once

#include <stdint.h>
#include <string.h>

// 电机类型标识
enum MotorType {
    DM4310,
    DM4310_48V,
    DM4340,
    DM4340_48V,
    DM6006,
    DM6248,
    DM8006,
    DM8009,
    DM10010L,
    DM10010,
    DMH3510,
    DMH6215,
    DMG6220,
    Num_Of_DMMotor,
    DJI_GM6020,
    DJI_C620,
    DJI_C610,
    DJI_GM6020_CURR,  // 电流控制版GM6020
};

// 大疆电机错误码（错误码优先级降序）
enum class DJIErr : uint8_t {
    NONE,                      // 无异常
    INACCESSIBLE,              // 无法访问电机芯片
    OVER_VOLT,                 // 过压
    WITHOUT_THREE_PHASE_LINE,  // 电机三相线未接入
    POSITION_LOST,             // 位置传感器数据丢失
    ABNORMAL_TEMP,             // 温度异常 (>=180度)
    UNKNOWN,                   // 未知错误
    FAIL_CALIBRATION,          // 校准失败
    OVER_TEMP,                 // 电机过热 (>=125度)
};

// 达妙的控制模式
enum class DMControlMode : uint8_t { MIT = 1, POS_VEL = 2, VEL = 3, POS_FORCE = 4 };

// 达妙电机错误码
enum class DMErr : uint8_t {
    DISABLE = 0x00,         // 失能
    ENABLE = 0x01,          // 使能正常
    OVER_VOLT = 0x08,       // 过压
    UNDER_VOLT = 0x09,      // 欠压
    OVER_CURR = 0x0A,       // 过流
    MOS_OVER_TEMP = 0x0B,   // MOS过温
    COIL_OVER_TEMP = 0x0C,  // 线圈过温
    COMM_LOST = 0x0D,       // 通讯丢失
    OVER_LOAD = 0x0E,       // 过载
    NONE = 0xFF             // 无/未知
};

// ------------------- 工具函数 -------------------
template <typename T>
static inline T clamp(T val, T min_val, T max_val)
{
    if (val < min_val)
        return min_val;
    else if (val > max_val)
        return max_val;
    else
        return val;
}

static inline uint16_t float_to_uint(float x, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    if (x > x_max)
        x = x_max;
    else if (x < x_min)
        x = x_min;
    return (uint16_t)((x - offset) * ((float)((1 << bits) - 1)) / span);
}

static inline float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int * span / ((float)((1 << bits) - 1))) + offset;
}
