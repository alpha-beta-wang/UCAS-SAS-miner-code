/**
 * Copyright (c) 2025 - UCAS-SAS
 * @file pid.h
 * @author Asphr (zhuzhenyan23@mails.ucas.ac.cn)
 * @brief  PID库
 * @version 1.0
 * @date Dec 13, 2025
 */
#pragma once

#ifdef __cplusplus

#include <cmath>
#include <cstdint>

#include "struct_typedef.h"

namespace Control {

enum class PidMode : uint8_t {
    Position = 0,  // 位置式 (普通PID)
    Delta = 1      // 增量式 (差分PID)
};

class Pid
{
public:
    /**
     * @brief 构造函数
     * @param mode PID模式 (Position 或 Delta)
     * @param kp, ki, kd PID参数
     * @param max_out 最大输出限制
     * @param max_iout 最大积分输出限制
     */
    Pid(PidMode mode, fp32 kp, fp32 ki, fp32 kd, fp32 max_out, fp32 max_iout);

    /**
     * @brief 计算 PID 输出
     * @param ref 反馈值 (Actual/Feedback)
     * @param set 设定值 (Target/Setpoint)
     * @return 计算后的控制量
     */
    fp32 update(fp32 ref, fp32 set);

    /**
     * @brief 清除 PID 内部状态 (误差、积分项等)
     */
    void clear();

    /**
     * @brief 动态调整 PID 参数 (调参用)
     */
    void setGains(fp32 kp, fp32 ki, fp32 kd);

private:
    // 限制幅度的辅助函数
    void limitMax(fp32 &input, fp32 max_val);

private:
    // 配置参数
    PidMode mode_;
    fp32 kp_;
    fp32 ki_;
    fp32 kd_;
    fp32 max_out_;
    fp32 max_iout_;

    // 运行时状态
    fp32 error_[3];  // 滚动误差，0:当前, 1:上次, 2:上上次
    fp32 p_out_;
    fp32 i_out_;
    fp32 d_out_;
    fp32 total_out_;
};

}  // namespace Control

#endif
