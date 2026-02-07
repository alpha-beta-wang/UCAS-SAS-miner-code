#include "tau_g.h"
#include "main.h"

static fp32 g_tau_g[7] = {0};
static uint8_t g_tau_g_valid_mask = 0; // bit0: 单次发送的第 1 帧接收，bit1: 第 2 帧接收
static uint32_t g_tau_g_last_tick = 0; // 上次接收时间戳，单位 ms

void SerialArm_joints_taug_encode(const SerialArm_joints_taug *input, int8_t *data_formated)
{
    SerialArm_joints_taug_formated data;
    data.state_taug = (int8_t)input->state_taug;

    data.joint0_or_reserved_taug = map_tau_to_i8(input->joint0_or_reserved_taug);
    data.joint14_taug = map_tau_to_i16(input->joint14_taug);
    data.joint25_taug = map_tau_to_i16(input->joint25_taug);
    data.joint36_taug = map_tau_to_i16(input->joint36_taug);

    memcpy(data_formated, &data, sizeof(SerialArm_joints_taug_formated));
}

void SerialArm_joints_taug_decode(const int8_t *data_formated, SerialArm_joints_taug *output)
{
    SerialArm_joints_taug_formated data;
    memcpy(&data, data_formated, sizeof(SerialArm_joints_taug_formated));

    output->state_taug = (int)data.state_taug;
    output->joint0_or_reserved_taug = map_i8_to_tau(data.joint0_or_reserved_taug);
    output->joint14_taug = map_i16_to_tau(data.joint14_taug);
    output->joint25_taug = map_i16_to_tau(data.joint25_taug);
    output->joint36_taug = map_i16_to_tau(data.joint36_taug);
}

// 接收函数，供 can 接收中断调用
void tau_g_on_rx_frame(const uint8_t data[8])
{
    SerialArm_joints_taug decoded;
    SerialArm_joints_taug_decode((const int8_t *)data, &decoded);

    g_tau_g_last_tick = HAL_GetTick();
    if (decoded.state_taug == 0) {
        g_tau_g[1] = decoded.joint14_taug;
        g_tau_g[2] = decoded.joint25_taug;
        g_tau_g[3] = decoded.joint36_taug;
        g_tau_g_valid_mask |= 0x01;
    }
    else if (decoded.state_taug == 1) {
        g_tau_g[4] = decoded.joint14_taug;
        g_tau_g[5] = decoded.joint25_taug;
        g_tau_g[6] = decoded.joint36_taug;
        g_tau_g_valid_mask |= 0x02;
    }
}

// 获取当前 tau_g 数据，要求先调用 tau_g_is_available() 确认数据有效
void tau_g_get(fp32 out_tau[7])
{
    memcpy(out_tau, g_tau_g, sizeof(g_tau_g));
}

// 检查 tau_g 数据是否有效，即 1 次发送的两帧数据均已接收
uint8_t tau_g_is_available(void)
{
    return (g_tau_g_valid_mask == 0x03);
}

// 检查 tau_g 数据是否在指定时间内更新过，用于 1 次发送两帧间隔的超时判断
uint8_t tau_g_is_fresh(uint32_t timeout_ms)
{
    if (g_tau_g_last_tick == 0) {
        return 0;
    }
    return (HAL_GetTick() - g_tau_g_last_tick) <= timeout_ms;
}

// 清除 tau_g 数据有效标志，重新接收数据
void tau_g_clear_available(void)
{
    g_tau_g_valid_mask = 0;
}
