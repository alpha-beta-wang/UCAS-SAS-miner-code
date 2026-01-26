/**
 ********************************************************************************
 * Copyright (c) 2026 - ~, UCAS-SAS
 * @file filter.h
 * @author Asphr (zhuzhenyan23@mails.ucas.ac.cn)
 * @brief  滤波器，包含卡尔曼滤波器等
 *      -# 如果您修改了此文件，请确保您的代码没有任何bug，更新版本号，写下您的名字和日期。
 * @date Jan 26, 2026
 * @version 1.0
 * @par Change Log：
 * <table>
 * <tr><th>Date        <th>Version  <th>Author     <th>Description
 * <tr><td>2026-01-26  <td> 1.0     <td>Asphr      <td>Creator
 ********************************************************************************
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstring>

namespace Control {

/* ================= 一阶低通滤波器 (IIR) ================= */
class LowPassFilter
{
public:
    /**
     * @brief 构造函数
     * @param time_const 时间常数 (tau = 1 / (2*pi*fc))，或者直接理解为平滑程度
     */
    LowPassFilter(float time_const = 0.0f);

    /**
     * @brief 设置截止频率
     * @param cutoff_freq_hz 截止频率 (Hz)。越小滤波越强，滞后越大。
     */
    void setCutoffFrequency(float cutoff_freq_hz);

    /**
     * @brief 核心计算函数
     * @param input 当前输入值
     * @param dt    当前时间间隔 (秒)
     * @return      滤波后的输出
     */
    float update(float input, float dt);

    // 清除状态
    void clear();

private:
    float time_const_;  // 时间常数
    float last_out_;    // 上次输出 (记忆)
    bool first_run_;    // 第一次运行标志
};

/* ================= 标量卡尔曼滤波器 (Scalar Kalman) ================= */
class KalmanFilter
{
public:
    /**
     * @brief 构造函数
     * @param Q 过程噪声协方差 (Process Noise):
     * 相信模型的程度。越大越相信测量值(响应快)，越小越相信预测(更平滑)。
     * @param R 测量噪声协方差 (Measurement Noise):
     * 相信传感器的程度。越大滤波越强(滞后大)，越小响应越快。
     */
    KalmanFilter(float Q, float R);

    /**
     * @brief 核心计算函数
     * @param measurement 当前测量值
     * @return            滤波后的估计值
     */
    float update(float measurement);

    void setQR(float Q, float R);
    void clear();

private:
    float Q_;  // 过程噪声
    float R_;  // 测量噪声

    float x_hat_;  // 状态估计值 (Posterior)
    float P_;      // 估计协方差 (Error Covariance)
    float K_;      // 卡尔曼增益 (Kalman Gain)

    bool first_run_;
};

}  // namespace Control
