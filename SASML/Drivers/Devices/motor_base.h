/**
 ********************************************************************************
 * Copyright (c) 2026 - ~, UCAS-SAS
 * @file motor_base.h
 * @author Asphr (zhuzhenyan23@mails.ucas.ac.cn)
 * @brief  电机库 基类
 *      -# 如果您修改了此文件，请确保您的代码没有任何bug，更新版本号，写下您的名字和日期。
 * @date Jan 24, 2026
 * @version 1.0
 * @par Change Log：
 * <table>
 * <tr><th>Date        <th>Version  <th>Author     <th>Description
 * <tr><td>2026-01-24  <td> 1.0     <td>Asphr      <td>Creator
 * </table>
 ********************************************************************************
 */
#pragma once

#include "drv_can.h"
#include "motor_def.h"

class MotorBase
{
public:
    MotorBase(uint16_t can_id, CAN_HandleTypeDef *hcan) : can_id_(can_id), hcan_(hcan) {}
    virtual ~MotorBase() = default;

    // --- 核心接收接口 ---
    // 解析CAN数据，返回是否解析成功（ID匹配）
    virtual bool update(const CanFrame &frame) = 0;

    // --- 统一反馈接口 (Getter) ---
    uint16_t getCanId() const
    {
        return can_id_;
    }

    // 获取累计角度 (单位：弧度)
    float getPosition() const
    {
        return position_;
    }

    // 获取速度 (单位：rad/s)
    float getVelocity() const
    {
        return velocity_;
    }

    // 获取力矩 (单位：Nm)
    float getTorque() const
    {
        return torque_;
    }

    // 获取温度 (摄氏度)
    float getTemperature() const
    {
        return temperature_;
    }

    // 检查是否离线, 需配合外部定时器调用
    bool isOffline(uint32_t current_tick, uint32_t timeout_ms = 100)
    {
        return (current_tick - last_update_tick_) > timeout_ms;
    }

protected:
    uint16_t can_id_;
    uint32_t last_update_tick_ = 0;
    CAN_HandleTypeDef *hcan_ = nullptr;

    // 统一状态变量
    float position_ = 0.0f;
    float velocity_ = 0.0f;
    float torque_ = 0.0f;
    float temperature_ = 0.0f;
};
