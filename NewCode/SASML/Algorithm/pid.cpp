#include "pid.h"

namespace Control {

Pid::Pid(PidMode mode, fp32 kp, fp32 ki, fp32 kd, fp32 max_out, fp32 max_iout)
    : _mode(mode),
      _kp(kp),
      _ki(ki),
      _kd(kd),
      _max_out(max_out),
      _max_iout(max_iout),
      _p_out(0.0f),
      _i_out(0.0f),
      _d_out(0.0f),
      _total_out(0.0f)
{
    _error[0] = _error[1] = _error[2] = 0.0f;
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
    _kp = kp;
    _ki = ki;
    _kd = kd;
}

void Pid::clear()
{
    _error[0] = _error[1] = _error[2] = 0.0f;
    _p_out = _i_out = _d_out = _total_out = 0.0f;
}

fp32 Pid::update(fp32 ref, fp32 set)
{
    // 滚动误差历史
    _error[2] = _error[1];
    _error[1] = _error[0];

    // 计算当前误差
    _error[0] = set - ref;

    if (_mode == PidMode::Position) {
        // --- 位置式 PID ---

        // P项
        _p_out = _kp * _error[0];

        // I项
        _i_out += _ki * _error[0];
        limitMax(_i_out, _max_iout);  // 积分限幅

        // D项 (基于误差的微分)
        // 原代码逻辑: Dbuf[0] = (pid->error[0] - pid->error[1])
        _d_out = _kd * (_error[0] - _error[1]);

        // 总输出
        _total_out = _p_out + _i_out + _d_out;
        limitMax(_total_out, _max_out);  // 输出限幅

    } else if (_mode == PidMode::Delta) {
        // --- 增量式 PID ---

        // P项: Kp * (e[k] - e[k-1])
        _p_out = _kp * (_error[0] - _error[1]);

        // I项: Ki * e[k]
        _i_out = _ki * _error[0];

        // D项: Kd * (e[k] - 2e[k-1] + e[k-2])
        fp32 delta_d = _error[0] - 2.0f * _error[1] + _error[2];
        _d_out = _kd * delta_d;

        // 增量式是累加到上次的输出上
        _total_out += _p_out + _i_out + _d_out;
        limitMax(_total_out, _max_out);
    }

    return _total_out;
}

}  // namespace Control