/**
 * Copyright (c) 2025 - UCAS-SAS
 * @file motor.h
 * @author Asphr (zhuzhenyan23@mails.ucas.ac.cn)
 * @brief  电机库
 * @version 1.0
 * @date Dec 13, 2025
 */
#pragma once

#ifdef __cplusplus

#include "struct_typedef.h"

namespace control {

class MotorBase
{
public:
    virtual ~MotorBase() {}
    virtual float getAngle() const = 0;
    virtual float getSpeed() const = 0;
    virtual float getTorque() const = 0;
    fp32 Out = 0.0f;
};

} // namespace control

#endif
