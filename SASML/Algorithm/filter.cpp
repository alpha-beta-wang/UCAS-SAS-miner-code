/**
 ********************************************************************************
 * Copyright (c) 2026 - ~, UCAS-SAS
 * @file filter.cpp
 * @author Asphr (zhuzhenyan23@mails.ucas.ac.cn)
 * @brief  滤波器，包含卡尔曼滤波器等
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
#include "filter.h"

namespace Control {

/* ================= LowPassFilter 实现 ================= */

LowPassFilter::LowPassFilter(float time_const)
    : time_const_(time_const), last_out_(0.0f), first_run_(true)
{
}

void LowPassFilter::setCutoffFrequency(float cutoff_freq_hz)
{
    if (cutoff_freq_hz > 0.0f) {
        // tau = 1 / (2 * pi * f_c)
        time_const_ = 1.0f / (2.0f * 3.14159265f * cutoff_freq_hz);
    }
    else {
        time_const_ = 0.0f;  // 关闭滤波
    }
}

float LowPassFilter::update(float input, float dt)
{
    // 第一次运行直接输出当前值，防止从0开始爬升
    if (first_run_) {
        last_out_ = input;
        first_run_ = false;
        return input;
    }

    // 如果时间常数为0或dt无效，不滤波
    if (time_const_ <= 0.0f || dt <= 0.0f) {
        last_out_ = input;
        return input;
    }

    // 计算滤波系数 alpha = dt / (dt + tau)
    float alpha = dt / (dt + time_const_);

    // IIR 滤波公式: y = alpha * x + (1 - alpha) * y_last
    float out = alpha * input + (1.0f - alpha) * last_out_;

    last_out_ = out;
    return out;
}

void LowPassFilter::clear()
{
    last_out_ = 0.0f;
    first_run_ = true;
}

/* ================= KalmanFilter 实现 ================= */

KalmanFilter::KalmanFilter(float Q, float R)
    : Q_(Q), R_(R), x_hat_(0.0f), P_(1.0f), K_(0.0f), first_run_(true)
{
}

void KalmanFilter::setQR(float Q, float R)
{
    Q_ = Q;
    R_ = R;
}

float KalmanFilter::update(float measurement)
{
    if (first_run_) {
        x_hat_ = measurement;
        P_ = 1.0f;
        first_run_ = false;
        return measurement;
    }

    // 1. 预测 (Prediction)
    // 假设状态不变 (x_hat_minus = x_hat_prev)
    // P_minus = P_prev + Q
    float x_hat_minus = x_hat_;
    float P_minus = P_ + Q_;

    // 2. 更新 (Update)
    // K = P_minus / (P_minus + R)
    K_ = P_minus / (P_minus + R_);

    // x_hat = x_hat_minus + K * (z - x_hat_minus)
    x_hat_ = x_hat_minus + K_ * (measurement - x_hat_minus);

    // P = (1 - K) * P_minus
    P_ = (1.0f - K_) * P_minus;

    return x_hat_;
}

void KalmanFilter::clear()
{
    first_run_ = true;
    P_ = 1.0f;
    x_hat_ = 0.0f;
}

}  // namespace Control