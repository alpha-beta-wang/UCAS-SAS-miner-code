/**
 ********************************************************************************
 * Copyright (c) 2025 - ~, UCAS-SAS
 * @file pid.h
 * @author Asphr (zhuzhenyan23@mails.ucas.ac.cn)
 * @brief  PID库
 *      -# 如果您修改了此文件，请确保您的代码没有任何bug，更新版本号，写下您的名字和日期。
 * @date Jan 26, 2026
 * @version 1.1
 ********************************************************************************
 */
#pragma once

#include <cmath>
#include <cstdint>

#include "filter.h"
#include "struct_typedef.h"

namespace Control {

enum class PidMode : uint8_t {
    Position = 0,  // 位置式 (普通PID)
    Delta = 1      // 增量式 (差分PID)
};

// 定义获取时间的函数指针类型，要求返回单位为【秒】的浮点数
using GetTimeCallback = fp32 (*)(void);

class Pid
{
public:
    /**
     * @brief 构造函数
     * @param mode PID模式 (Position 或 Delta)
     * @param kp, ki, kd PID参数
     * @param max_out 最大输出限制
     * @param max_iout 最大积分输出限制
     * @param filter_q 卡尔曼过程噪声 Q (默认0.001). 越小越滞后但越平滑
     * @param filter_r 卡尔曼测量噪声 R (默认0.01). 越大越滞后但越平滑
     */
    Pid(PidMode mode,
        fp32 kp,
        fp32 ki,
        fp32 kd,
        fp32 max_out,
        fp32 max_iout,
        fp32 filter_q = 0.001f,
        fp32 filter_r = 0.01f);

    /**
     * @brief [静态方法] 全局注册时间函数
     * @note  只需在程序初始化时调用一次，所有 Pid 对象都会自动使用它
     */
    static void initTimeFunc(GetTimeCallback get_time_func);

    /**
     * @brief [推荐] 自动计算 dt 的 update 函数
     * @note 必须先调用 registerTimeFunc 注册时间函数，否则返回 0
     * @param ref 反馈值
     * @param set 设定值
     * @return 控制量
     */
    fp32 update(fp32 ref, fp32 set);
    /**
     * @brief 计算 PID 输出
     * @param ref 反馈值 (Actual/Feedback)
     * @param set 设定值 (Target/Setpoint)
     * @param dt  当前控制周期的时间间隔 (单位: 秒)
     * @return 计算后的控制量
     */
    fp32 update(fp32 ref, fp32 set, fp32 dt);

    /**
     * @brief 清除 PID 内部状态 (误差、积分项等)
     */
    void clear();

    /**
     * @brief 动态调整 PID 参数 (调参用)
     */
    void setGains(fp32 kp, fp32 ki, fp32 kd);

    /**
     * @brief 动态调整卡尔曼滤波参数 (用于调试微分项平滑度)
     * @param q 过程噪声 (信任模型)
     * @param r 测量噪声 (信任传感器)
     */
    void setFilterParams(fp32 q, fp32 r);

    // --- 高级功能设置 ---
    void setDeadzone(fp32 deadzone);
    void setIntegralRange(fp32 range);
    void setDerivativeOnMeasurement(bool enable);
    // 设置最大允许的时间间隔 (防止断点调试或阻塞后积分爆炸)
    void setMaxDt(fp32 max_dt);

private:
    // 限制幅度的辅助函数
    void limitMax(fp32 &input, fp32 max_val);

private:
    // 配置参数
    PidMode mode_;
    fp32 kp_, ki_, kd_;
    fp32 max_out_;
    fp32 max_iout_;

    fp32 deadzone_;          // 死区
    fp32 integral_range_;    // 积分分离范围
    bool deriv_on_measure_;  // 是否对测量值微分

    // --- 自动 dt 相关 ---
    static GetTimeCallback get_time_func_;  // 时间获取回调
    fp32 last_timestamp_;            // 上次计算的时间戳
    fp32 max_dt_;                    // 最大允许 dt (默认 0.1s)
    bool is_first_run_;              // 是否第一次运行

    // 运行时状态
    fp32 error_[3];  // 滚动误差，0:当前, 1:上次, 2:上上次
    fp32 last_ref_;  // 上一次的测量值 (用于微分先行)

    fp32 p_out_;
    fp32 i_out_;
    fp32 d_out_;
    fp32 total_out_;

    KalmanFilter d_filter_;
};

}  // namespace Control
