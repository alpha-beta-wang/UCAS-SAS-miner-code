/**
 ********************************************************************************
 * Copyright (c) 2026 - ~, UCAS-SAS
 * @file motor_ctrl.h
 * @author Asphr (zhuzhenyan23@mails.ucas.ac.cn)
 * @brief  电机控制库 (基于大疆电机 + PID)
 *      -# 如果您修改了此文件，请确保您的代码没有任何bug，更新版本号，写下您的名字和日期。
 * @date Jan 26, 2026
 * @version 1.0
 * @par Change Log：
 * <table>
 * <tr><th>Date        <th>Version  <th>Author     <th>Description
 * <tr><td>2026-01-24  <td> 1.0     <td>Asphr      <td>Creator
 * </table>
 ********************************************************************************
 */
#pragma once

#include <cstdint>

#include "motor_def.h"
#include "motor_dji.h"
#include "pid.h"

namespace Control {

class MotorCtrlBase
{
public:
    virtual ~MotorCtrlBase() = default;
    virtual void setTarget(float target) = 0;  // 设定目标 (速度: rad/s, 位置: rad)
    virtual void incTarget(float delta) = 0;   // 目标增量
    virtual void update() = 0;                 // 运行一轮控制
};

// -------------------- 速度环控制 --------------------
class DJISpeedCtrl : public MotorCtrlBase
{
public:
    DJISpeedCtrl(DJIMotor *motor, const Pid &speed_pid)
        : motor_(motor), speed_pid_(speed_pid), target_speed_(0.0f)
    {
    }

    void setTarget(float target) override
    {
        target_speed_ = target;
    }

    void incTarget(float delta) override
    {
        target_speed_ += delta;
    }

    void reset()
    {
        speed_pid_.clear();
        target_speed_ = 0.0f;
    }

    void update() override
    {
        // PID 输出单位与 setOutput 一致，取决于 PID max_out 配置
        float output = speed_pid_.update(motor_->getVelocity(), target_speed_);
        motor_->setOutput(static_cast<int16_t>(output));
    }

    Pid &pid()
    {
        return speed_pid_;
    }

private:
    DJIMotor *motor_;
    Pid speed_pid_;
    float target_speed_;
};

// -------------------- 位置环(速度内环) --------------------
class DJIPosCtrl : public MotorCtrlBase
{
public:
    DJIPosCtrl(DJIMotor *motor, const Pid &pos_pid, const Pid &speed_pid, float speed_limit = 0.0f)
        : motor_(motor),
          pos_pid_(pos_pid),
          speed_pid_(speed_pid),
          target_pos_(0.0f),
          speed_limit_(speed_limit)
    {
    }

    void setTarget(float target) override
    {
        target_pos_ = target;
    }

    void incTarget(float delta) override
    {
        target_pos_ += delta;
    }

    void reset()
    {
        pos_pid_.clear();
        speed_pid_.clear();
        target_pos_ = 0.0f;
    }

    void setSpeedLimit(float limit)
    {
        speed_limit_ = limit;
    }

    void update() override
    {
        float pos = motor_->getPosition();
        float vel = motor_->getVelocity();

        float speed_ref = pos_pid_.update(pos, target_pos_);
        if (speed_limit_ > 0.0f) {
            speed_ref = clamp<float>(speed_ref, -speed_limit_, speed_limit_);
        }

        float output = speed_pid_.update(vel, speed_ref);
        motor_->setOutput(static_cast<int16_t>(output));
    }

    Pid &outerPid()
    {
        return pos_pid_;
    }

    Pid &innerPid()
    {
        return speed_pid_;
    }

private:
    DJIMotor *motor_;
    Pid pos_pid_;
    Pid speed_pid_;
    float target_pos_;
    float speed_limit_;
};

}  // namespace Control
