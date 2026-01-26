/**
 ********************************************************************************
 * Copyright (c) 2026 - ~, UCAS-SAS
 * @file motor_damiao.h
 * @author Asphr (zhuzhenyan23@mails.ucas.ac.cn)
 * @brief  电机库 达妙电机类
 *      -# 如果您修改了此文件，请确保您的代码没有任何bug，更新版本号，写下您的名字和日期。
 * @date Jan 24, 2026
 * @version 1.0
 ********************************************************************************
 */
#pragma once

#include <cstring>  // for memcpy
#include "motor_base.h"

// 达妙电机参数限制定义
typedef struct
{
    float P_MAX;  // Position Max (rad)
    float V_MAX;  // Velocity Max (rad/s)
    float T_MAX;  // Torque Max (Nm)
} DMLimits;

const DMLimits limit_param[Num_Of_DMMotor] = {
    {12.5, 30, 10},   // DM4310
    {12.5, 50, 10},   // DM4310_48V
    {12.5, 8, 28},    // DM4340
    {12.5, 10, 28},   // DM4340_48V
    {12.5, 45, 20},   // DM6006
    {12.5, 45, 100},  // DM6248
    {12.5, 45, 40},   // DM8006
    {12.5, 45, 54},   // DM8009
    {12.5, 25, 200},  // DM10010L
    {12.5, 20, 200},  // DM10010
    {12.5, 280, 1},   // DMH3510
    {12.5, 45, 10},   // DMH6215
    {12.5, 45, 10}    // DMG6220
};

class DMMotor : public MotorBase
{
public:
    DMMotor(uint16_t master_id, uint16_t slave_id, CAN_HandleTypeDef *hcan, MotorType type);

    uint16_t getMasterId() const
    {
        return master_id_;
    }
    DMErr getErrorCode() const
    {
        return error_code_;
    }
    DMControlMode getControlMode() const
    {
        return control_mode_;
    }

    // --- 实现基类解析 ---
    bool update(const CanFrame &frame) override;

    bool setMitGains(float kp, float kd);

    // --- MIT 模式 ---
    uint8_t controlMit(float p_des, float v_des, float t_ff);

    // --- 位置速度模式 (Pos-Vel) ---
    uint8_t controlPosVel(float p_des, float v_des);

    // --- 速度模式 (Vel) ---
    uint8_t controlVel(float v_des);

    // --- 力位混合控制模式 (Pos-Force) ---
    uint8_t controlPosForce(float p_des, uint16_t vel_des, uint16_t i_des);

    // --- 使能/失能/保存零点/清除错误 ---
    uint8_t enable();
    uint8_t disable();
    uint8_t setZero();
    uint8_t clearError();

    // --- 切换控制模式 ---
    uint8_t switchControlMode(DMControlMode mode);

private:
    MotorType type_;
    uint16_t master_id_;
    DMControlMode control_mode_ = DMControlMode::MIT;
    DMLimits limits_;
    DMErr error_code_ = DMErr::NONE;
    float mit_kp_ = 0.0f;
    float mit_kd_ = 0.0f;

    uint8_t controlCmd(uint8_t cmd);
    uint8_t readParam(uint8_t RID);
    uint8_t writeParam(uint8_t RID, const uint8_t data[4]);
};
