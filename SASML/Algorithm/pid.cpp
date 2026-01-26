/**
 ********************************************************************************
 * Copyright (c) 2025 - ~, UCAS-SAS
 * @file pid.cpp
 * @author Asphr (zhuzhenyan23@mails.ucas.ac.cn)
 * @brief  PID库, 逻辑来自原c语言实现, 增加滤波、死区控制等优化
 *      -# 如果您修改了此文件，请确保您的代码没有任何bug，更新版本号，写下您的名字和日期。
 * @date Jan 26, 2025
 * @version 1.1
 * @par Change Log：
 * <table>
 * <tr><th>Date        <th>Version  <th>Author     <th>Description
 * <tr><td>2025-12-13  <td> 1.0     <td>Asphr      <td>Creator
 * <tr><td>2026-01-26  <td> 1.1     <td>Asphr      <td>增加自动dt计算和卡尔曼滤波，
 *                                                     死区控制等优化.
 * </table>
 ********************************************************************************
 */
#include "pid.h"

namespace Control {

GetTimeCallback Pid::get_time_func_ = nullptr;

void Pid::initTimeFunc(GetTimeCallback get_time_func)
{
    get_time_func_ = get_time_func;
}

Pid::Pid(PidMode mode,
         fp32 kp,
         fp32 ki,
         fp32 kd,
         fp32 max_out,
         fp32 max_iout,
         fp32 filter_q,
         fp32 filter_r)
    : mode_(mode),
      kp_(kp),
      ki_(ki),
      kd_(kd),
      max_out_(max_out),
      max_iout_(max_iout),
      deadzone_(0.0f),
      integral_range_(0.0f),
      deriv_on_measure_(false),
      p_out_(0.0f),
      i_out_(0.0f),
      d_out_(0.0f),
      total_out_(0.0f),
      last_ref_(0.0f),
      d_filter_(filter_q, filter_r),
      last_timestamp_(0.0f),
      max_dt_(0.1f),  // 默认最大 dt 为 100ms
      is_first_run_(true)
{
    error_[0] = error_[1] = error_[2] = 0.0f;
}

void Pid::limitMax(fp32 &input, fp32 max_val)
{
    if (input > max_val) {
        input = max_val;
    }
    else if (input < -max_val) {
        input = -max_val;
    }
}

void Pid::setGains(fp32 kp, fp32 ki, fp32 kd)
{
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}

void Pid::setFilterParams(fp32 q, fp32 r)
{
    d_filter_.setQR(q, r);
}

void Pid::setDeadzone(fp32 deadzone)
{
    deadzone_ = deadzone;
}
void Pid::setIntegralRange(fp32 range)
{
    integral_range_ = range;
}
void Pid::setDerivativeOnMeasurement(bool enable)
{
    deriv_on_measure_ = enable;
}
void Pid::setMaxDt(fp32 max_dt)
{
    max_dt_ = max_dt;
}

void Pid::clear()
{
    error_[0] = error_[1] = error_[2] = 0.0f;
    p_out_ = i_out_ = d_out_ = total_out_ = 0.0f;
    last_ref_ = 0.0f;
    d_filter_.clear();  // 重置卡尔曼滤波器状态
}

fp32 Pid::update(fp32 ref, fp32 set)
{
    if (get_time_func_ == nullptr) {
        return 0.0f;
    }

    fp32 now = get_time_func_();
    fp32 dt = 0.0f;

    if (is_first_run_) {
        is_first_run_ = false;
        dt = 0.001f;  // 默认 1ms，避免除以0
    }
    else {
        dt = now - last_timestamp_;
    }

    last_timestamp_ = now;

    // --- 异常时间处理 ---
    if (dt <= 0.000001f) {
        dt = 0.000001f;
    }
    // 防止积分项瞬间爆炸 (Integral Explosion)
    if (dt > max_dt_) {
        dt = max_dt_;
    }
    return update(ref, set, dt);
}
fp32 Pid::update(fp32 ref, fp32 set, fp32 dt)
{
    // 防止除以0
    if (dt <= 0.000001f) return total_out_;

    error_[2] = error_[1];
    error_[1] = error_[0];

    fp32 raw_error = set - ref;

    // 死区处理
    if (std::abs(raw_error) < deadzone_) {
        error_[0] = 0.0f;
    }
    else {
        error_[0] = raw_error;
    }

    if (mode_ == PidMode::Position) {
        // ================= 位置式 PID =================

        // --- P项 ---
        p_out_ = kp_ * error_[0];

        // --- I项 (带积分分离) ---
        if (integral_range_ == 0.0f || std::abs(error_[0]) < integral_range_) {
            i_out_ += ki_ * error_[0] * dt;
            limitMax(i_out_, max_iout_);
        }

        // --- D项 (卡尔曼滤波) ---
        fp32 raw_diff;

        if (deriv_on_measure_) {
            // 对测量值微分 (防止目标改变时的冲击)
            raw_diff = -(ref - last_ref_) / dt;
        }
        else {
            // 对误差微分
            raw_diff = (error_[0] - error_[1]) / dt;
        }

        fp32 filtered_diff = d_filter_.update(raw_diff);

        d_out_ = kd_ * filtered_diff;

        // --- 总输出 ---
        total_out_ = p_out_ + i_out_ + d_out_;
        limitMax(total_out_, max_out_);
    }
    else if (mode_ == PidMode::Delta) {
        // ================= 增量式 PID =================
        // 增量式结构通常不对中间变量进行重型滤波，

        p_out_ = kp_ * (error_[0] - error_[1]);
        i_out_ = ki_ * error_[0] * dt;

        fp32 delta_diff = (error_[0] - 2.0f * error_[1] + error_[2]) / dt;

        d_out_ = kd_ * delta_diff;

        total_out_ += p_out_ + i_out_ + d_out_;
        limitMax(total_out_, max_out_);
    }

    last_ref_ = ref;
    return total_out_;
}

}  // namespace Control