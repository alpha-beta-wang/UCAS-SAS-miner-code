/**
 ********************************************************************************
 * Copyright (c) 2026 - ~, UCAS-SAS
 * @file motor_dji.cpp
 * @author Asphr (zhuzhenyan23@mails.ucas.ac.cn)
 * @brief  电机库 大疆电机类
 *      -# 如果您修改了此文件，请确保您的代码没有任何bug，更新版本号，写下您的名字和日期。
 * @date Jan 26, 2026
 * @version 1.0
 * @par Change Log：
 * <table>
 * <tr><th>Date        <th>Version  <th>Author     <th>Description
 * <tr><td>2026-01-26  <td> 1.0     <td>Asphr      <td>Creator
 * </table>
 ********************************************************************************
 */
#include "motor_dji.h"

DJIMotor::DJIMotor(uint16_t id, CAN_HandleTypeDef *hcan, MotorType type) : MotorBase(id, hcan), type_(type)
{
    uint8_t type_index = static_cast<uint8_t>(type_) - static_cast<uint8_t>(MotorType::DJI_GM6020);
    ratio_ = reduction_ratio[type_index];
    feedback_code_ = feedback_function_code[type_index];
    cmd_code_low_ = cmd_function_code_low[type_index];
    cmd_code_high_ = cmd_function_code_high[type_index];
}

bool DJIMotor::update(const CanFrame &frame)
{
    uint16_t expected_id = feedback_code_ + can_id_;
    if (expected_id != frame.id) return false;

    uint16_t raw_angle = (uint16_t(frame.data[0]) << 8) | frame.data[1];
    int16_t raw_speed_rpm = (int16_t(frame.data[2]) << 8) | frame.data[3];
    int16_t raw_current = (int16_t(frame.data[4]) << 8) | frame.data[5];
    uint8_t raw_temp = frame.data[6];
    uint8_t err_val = frame.data[7];
    error_code_ = (DJIErr)err_val;

    if (!encoder_init_) {
        last_raw_angle_ = raw_angle;
        encoder_offset_ = raw_angle;
        encoder_init_ = true;
    }

    uint16_t diff = raw_angle - last_raw_angle_;
    if (diff > FULL_ROTATION / 2)
        round_cnt_--;
    else if (diff < -FULL_ROTATION / 2)
        round_cnt_++;
    last_raw_angle_ = raw_angle;

    float total_encoder = round_cnt_ * FULL_ROTATION + raw_angle - encoder_offset_;
    position_ = (total_encoder / FULL_ROTATION) * (2.0f * PI) / ratio_;

    velocity_ = (raw_speed_rpm / 60.0f) * (2.0f * PI) / ratio_;

    torque_ = (float)raw_current;

    temperature_ = (float)raw_temp;

    last_update_tick_ = HAL_GetTick();

    return true;
}

void DJIMotor::setOutput(int16_t output)
{
    if (type_ == MotorType::DJI_GM6020) {
        output_ = clamp<int16_t>(output, -25000, 25000);
    }
    else {
        output_ = clamp<int16_t>(output, -16384, 16384);
    }
}
