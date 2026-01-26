/**
 ********************************************************************************
 * Copyright (c) 2026 - ~, UCAS-SAS
 * @file motor_damiao.cpp
 * @author Asphr (zhuzhenyan23@mails.ucas.ac.cn)
 * @brief  电机库 达妙电机类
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
#include "motor_damiao.h"

DMMotor::DMMotor(uint16_t master_id, uint16_t slave_id, CAN_HandleTypeDef *hcan, MotorType type)
    : MotorBase(slave_id, hcan), type_(type), master_id_(master_id)
{
    limits_ = limit_param[type_];
    readParam(0x0A);
}

bool DMMotor::update(const CanFrame &frame)
{
    if (frame.id != master_id_) return false;

    const uint8_t *data = frame.data;

    if (data[2] == 0x33 || data[2] == 0x55) {
        uint16_t slave_id = (uint16_t(data[1]) << 8) | data[0];
        if (slave_id != can_id_) return false;

        if (data[3] == 0x0A) control_mode_ = (DMControlMode)(data[4]);
        return true;
    }

    uint16_t slave_id = data[0] & 0x0F;
    if (slave_id != can_id_) return false;

    uint8_t err_val = (data[0] >> 4) & 0x0F;
    error_code_ = (DMErr)err_val;

    uint16_t p_int = (uint16_t(data[1]) << 8) | data[2];
    uint16_t v_int = (uint16_t(data[3]) << 4) | (data[4] >> 4);
    uint16_t t_int = (uint16_t(data[4] & 0xF) << 8) | data[5];

    position_ = uint_to_float(p_int, -limits_.P_MAX, limits_.P_MAX, 16);
    velocity_ = uint_to_float(v_int, -limits_.V_MAX, limits_.V_MAX, 12);
    torque_ = uint_to_float(t_int, -limits_.T_MAX, limits_.T_MAX, 12);

    temperature_ = (float)data[7];

    return true;
}

bool DMMotor::setMitGains(float kp, float kd)
{
    if (kp != 0.0f && kd == 0.0f) return false;
    mit_kp_ = kp;
    mit_kd_ = kd;
    return true;
}

uint8_t DMMotor::controlMit(float p_des, float v_des, float t_ff)
{
    CanFrame f;
    f.id = can_id_;
    f.len = 8;

    uint16_t p_u = float_to_uint(p_des, -limits_.P_MAX, limits_.P_MAX, 16);
    uint16_t v_u = float_to_uint(v_des, -limits_.V_MAX, limits_.V_MAX, 12);
    uint16_t kp_u = float_to_uint(mit_kp_, 0.0f, 500.0f, 12);
    uint16_t kd_u = float_to_uint(mit_kd_, 0.0f, 5.0f, 12);
    uint16_t t_u = float_to_uint(t_ff, -limits_.T_MAX, limits_.T_MAX, 12);

    f.data[0] = p_u >> 8;
    f.data[1] = p_u & 0xFF;
    f.data[2] = v_u >> 4;
    f.data[3] = ((v_u & 0xF) << 4) | ((kp_u >> 8) & 0xF);
    f.data[4] = kp_u & 0xFF;
    f.data[5] = kd_u >> 4;
    f.data[6] = ((kd_u & 0xF) << 4) | ((t_u >> 8) & 0xF);
    f.data[7] = t_u & 0xFF;
    return CANx_SendData(hcan_, f);
}

uint8_t DMMotor::controlPosVel(float p_des, float v_des)
{
    CanFrame f;
    f.id = 0x100 + can_id_;
    f.len = 8;
    memcpy(&f.data[0], &p_des, sizeof(float));
    memcpy(&f.data[4], &v_des, sizeof(float));
    return CANx_SendData(hcan_, f);
}

uint8_t DMMotor::controlVel(float v_des)
{
    CanFrame f;
    f.id = 0x200 + can_id_;
    f.len = 8;
    memset(f.data, 0, 8);
    memcpy(&f.data[0], &v_des, sizeof(float));
    return CANx_SendData(hcan_, f);
}

uint8_t DMMotor::controlPosForce(float p_des, uint16_t vel_des, uint16_t i_des)
{
    CanFrame f;
    f.id = 0x300 + can_id_;
    f.len = 8;
    memcpy(&f.data[0], &p_des, sizeof(float));
    memcpy(&f.data[4], &vel_des, sizeof(uint16_t));
    memcpy(&f.data[6], &i_des, sizeof(uint16_t));
    return CANx_SendData(hcan_, f);
}

uint8_t DMMotor::enable()
{
    return controlCmd(0xFC);
}
uint8_t DMMotor::disable()
{
    return controlCmd(0xFD);
}
uint8_t DMMotor::setZero()
{
    return controlCmd(0xFE);
}
uint8_t DMMotor::clearError()
{
    return controlCmd(0xFB);
}

uint8_t DMMotor::switchControlMode(DMControlMode mode)
{
    uint8_t write_data[4] = {(uint8_t)mode, 0x00, 0x00, 0x00};
    uint8_t RID = 0x0A;
    return writeParam(RID, write_data);
}

uint8_t DMMotor::controlCmd(uint8_t cmd)
{
    CanFrame f;
    f.id = can_id_;
    f.len = 8;
    memset(f.data, 0xFF, 7);
    f.data[7] = cmd;
    return CANx_SendData(hcan_, f);
}

uint8_t DMMotor::readParam(uint8_t RID)
{
    CanFrame send_data;
    send_data.id = 0x7FF;
    send_data.len = 8;
    uint8_t can_low = can_id_ & 0xff;
    uint8_t can_high = (can_id_ >> 8) & 0xff;
    send_data.data[0] = can_low;
    send_data.data[1] = can_high;
    send_data.data[2] = 0x33;
    send_data.data[3] = RID;
    send_data.data[4] = 0x00;
    send_data.data[5] = 0x00;
    send_data.data[6] = 0x00;
    send_data.data[7] = 0x00;
    return CANx_SendData(hcan_, send_data);
}

uint8_t DMMotor::writeParam(uint8_t RID, const uint8_t data[4])
{
    CanFrame send_data;
    send_data.id = 0x7FF;
    send_data.len = 8;
    uint8_t can_low = can_id_ & 0xff;
    uint8_t can_high = (can_id_ >> 8) & 0xff;
    send_data.data[0] = can_low;
    send_data.data[1] = can_high;
    send_data.data[2] = 0x55;
    send_data.data[3] = RID;
    send_data.data[4] = data[0];
    send_data.data[5] = data[1];
    send_data.data[6] = data[2];
    send_data.data[7] = data[3];
    return CANx_SendData(hcan_, send_data);
}
