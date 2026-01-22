#include "pid.h"

namespace Control {

Pid::Pid(PidMode mode, fp32 kp, fp32 ki, fp32 kd, fp32 max_out, fp32 max_iout)
    : mode_(mode),
      kp_(kp),
      ki_(ki),
      kd_(kd),
      max_out_(max_out),
      max_iout_(max_iout),
      p_out_(0.0f),
      i_out_(0.0f),
      d_out_(0.0f),
      total_out_(0.0f)
{
    error_[0] = error_[1] = error_[2] = 0.0f;
}

void Pid::limitMax(fp32 &input, fp32 max_val)
{
    if (input > max_val) {
        input = max_val;
    } else if (input < -max_val) {
        input = -max_val;
    }
}

void Pid::setGains(fp32 kp, fp32 ki, fp32 kd)
{
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}

void Pid::clear()
{
    error_[0] = error_[1] = error_[2] = 0.0f;
    p_out_ = i_out_ = d_out_ = total_out_ = 0.0f;
}

fp32 Pid::update(fp32 ref, fp32 set)
{
    error_[2] = error_[1];
    error_[1] = error_[0];

    error_[0] = set - ref;

    if (mode_ == PidMode::Position) {
        // --- 位置式 PID ---

        p_out_ = kp_ * error_[0];

        i_out_ += ki_ * error_[0];
        limitMax(i_out_, max_iout_);  // 积分限幅

        d_out_ = kd_ * (error_[0] - error_[1]);

        // 总输出
        total_out_ = p_out_ + i_out_ + d_out_;
        limitMax(total_out_, max_out_);  // 输出限幅

    } else if (mode_ == PidMode::Delta) {
        // --- 增量式 PID ---

        p_out_ = kp_ * (error_[0] - error_[1]);

        i_out_ = ki_ * error_[0];

        fp32 delta_d = error_[0] - 2.0f * error_[1] + error_[2];
        d_out_ = kd_ * delta_d;

        // 增量式是累加到上次的输出上
        total_out_ += p_out_ + i_out_ + d_out_;
        limitMax(total_out_, max_out_);
    }

    return total_out_;
}

}  // namespace Control