/**
 ********************************************************************************
 * Copyright (c) 2026 - ~, UCAS-SAS
 * @file motor_dji.h
 * @author Asphr (zhuzhenyan23@mails.ucas.ac.cn)
 * @brief  电机库 大疆电机类
 *      -# 如果您修改了此文件，请确保您的代码没有任何bug，更新版本号，写下您的名字和日期。
 * @date Jan 25, 2026
 * @version 1.0
 ********************************************************************************
 */
#pragma once

#include <cstring>  // for memcpy
#include "motor_base.h"

#define FULL_ROTATION 8192.0f  // 编码器每圈脉冲数
#define PI 3.14159265f

const fp32 reduction_ratio[4] = {
    1.0f,   // GM6020
    19.2f,  // C620 (M3508)
    36.0f,  // C610 (M2006)
    1.0f    // GM6020_CURR
};

const uint16_t feedback_function_code[4] = {
    0x204,  // GM6020
    0x200,  // C620 (M3508)
    0x200,  // C610 (M2006)
    0x204   // GM6020_CURR
};

const uint16_t cmd_function_code_low[4] = {
    0x1FF,  // GM6020
    0x200,  // C620 (M3508)
    0x200,  // C610 (M2006)
    0x1FE   // GM6020_CURR
};
const uint16_t cmd_function_code_high[4] = {
    0x2FF,  // GM6020
    0x1FF,  // C620 (M3508)
    0x1FF,  // C610 (M2006)
    0x2FE   // GM6020_CURR
};

class DJIMotor : public MotorBase
{
public:
    DJIMotor(uint16_t id, CAN_HandleTypeDef *hcan, MotorType type);

    int16_t getOutput() const
    {
        return output_;
    }
    DJIErr getErrorCode() const
    {
        return error_code_;
    }

    uint16_t getCmdCodeLow() const
    {
        return cmd_code_low_;
    }
    uint16_t getCmdCodeHigh() const
    {
        return cmd_code_high_;
    }
    uint16_t getFeedbackCode() const
    {
        return feedback_code_;
    }

    // --- 实现基类解析 ---
    bool update(const CanFrame &frame) override;

    // --- 设置输出电流/电压 ---
    void setOutput(int16_t output);

private:
    MotorType type_;
    fp32 ratio_;
    uint16_t cmd_code_low_;
    uint16_t cmd_code_high_;
    uint16_t feedback_code_;
    DJIErr error_code_ = DJIErr::NONE;

    // 多圈解算变量
    bool encoder_init_ = false;
    uint16_t last_raw_angle_ = 0;
    uint16_t encoder_offset_ = 0;
    int32_t round_cnt_ = 0;

    // 待发送的控制值
    int16_t output_ = 0;
};

template <uint8_t N>
uint8_t djiMotorControl(CAN_HandleTypeDef *hcan, DJIMotor *(&motors)[N])
{
    CanFrame frame_low, frame_high;
    bool low = false;
    bool high = false;
    uint8_t is_success = 1;
    frame_low.id = motors[0]->getCmdCodeLow();
    frame_high.id = motors[0]->getCmdCodeHigh();
    frame_low.len = 8;
    frame_high.len = 8;
    memset(frame_low.data, 0, 8);
    memset(frame_high.data, 0, 8);
    for (uint8_t i = 0; i < N; i++) {
        int16_t output = motors[i]->getOutput();
        if (motors[i]->getCanId() <= 4) {
            low = true;
            frame_low.data[motors[i]->getCanId() * 2 - 2] = (output >> 8) & 0xFF;
            frame_low.data[motors[i]->getCanId() * 2 - 1] = output & 0xFF;
        }
        else if (motors[i]->getCanId() <= 8) {
            high = true;
            frame_high.data[0 + (motors[i]->getCanId() - 5) * 2] = (output >> 8) & 0xFF;
            frame_high.data[1 + (motors[i]->getCanId() - 5) * 2] = output & 0xFF;
        }
    }
    if (low) {
        is_success &= CANx_SendData(hcan, frame_low);
    }
    if (high) {
        is_success &= CANx_SendData(hcan, frame_high);
    }
    return is_success;
}

inline uint8_t djiMotorControl(CAN_HandleTypeDef *hcan, DJIMotor *motor)
{
    DJIMotor *motors[1] = {motor};
    return djiMotorControl(hcan, motors);
}

