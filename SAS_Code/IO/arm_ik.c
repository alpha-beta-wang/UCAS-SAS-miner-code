#include "arm_ik.h"
#include "main.h"
#include <string.h>

// 裁剪映射
#define ARM_IK_CLIP_AND_MAP(value, old_max, new_max) \
    ((value) <= -(old_max) ? -(new_max) : ((value) >= (old_max) ? (new_max) : ((value) * (new_max) / (old_max))))

int16_t arm_angle_to_i16(fp32 rad)
{
    return (int16_t)ARM_IK_CLIP_AND_MAP(rad, PI, INT16_MAX);
}

fp32 arm_i16_to_angle(int16_t v)
{
    return ((fp32)v / (fp32)INT16_MAX) * PI;
}

int8_t arm_angle_to_i8(fp32 rad)
{
    return (int8_t)ARM_IK_CLIP_AND_MAP(rad, PI, INT8_MAX);
}

fp32 arm_i8_to_angle(int8_t v)
{
    return ((fp32)v / (fp32)INT8_MAX) * PI;
}

int8_t arm_pos_mm_to_i8(fp32 mm)
{
    return (int8_t)ARM_IK_CLIP_AND_MAP(mm, ARM_IK_POS_MAX_MM, INT8_MAX);
}

fp32 arm_i8_to_pos_mm(int8_t v)
{
    return ((fp32)v / (fp32)INT8_MAX) * ARM_IK_POS_MAX_MM;
}

// 编解码
void arm_joints_encode(int8_t state, fp32 j14, fp32 j25, fp32 j36, uint8_t out[8])
{
    SerialArm_joints_formated_t data;
    data.state = state;
    data.joint0_or_reserved = 0;
    data.joint14 = arm_angle_to_i16(j14);
    data.joint25 = arm_angle_to_i16(j25);
    data.joint36 = arm_angle_to_i16(j36);
    memcpy(out, &data, sizeof(data));
}

void arm_joints_decode(const uint8_t in[8], SerialArm_joints_formated_t *out)
{
    memcpy(out, in, sizeof(SerialArm_joints_formated_t));
}

void arm_pose_encode(const ArmPose *pose, uint8_t out[8])
{
    SerialArm_pose_formated_t data;
    data.x = arm_pos_mm_to_i8(pose->x);
    data.y = arm_pos_mm_to_i8(pose->y);
    data.z = arm_pos_mm_to_i8(pose->z);
    data.roll = arm_angle_to_i8(pose->roll);
    data.pitch = arm_angle_to_i16(pose->pitch);
    data.yaw = arm_angle_to_i16(pose->yaw);
    memcpy(out, &data, sizeof(data));
}

void arm_pose_decode(const uint8_t in[8], ArmPose *pose)
{
    SerialArm_pose_formated_t data;
    memcpy(&data, in, sizeof(data));
    pose->x = arm_i8_to_pos_mm(data.x);
    pose->y = arm_i8_to_pos_mm(data.y);
    pose->z = arm_i8_to_pos_mm(data.z);
    pose->roll = arm_i8_to_angle(data.roll);
    pose->pitch = arm_i16_to_angle(data.pitch);
    pose->yaw = arm_i16_to_angle(data.yaw);
}

// q_cmd 组帧/缓存
static fp32 g_q_cmd[7] = {0};
static uint8_t g_q_cmd_valid_mask = 0; // bit0: state0, bit1: state1
static uint32_t g_q_cmd_state_tick[2] = {0, 0};

void arm_q_cmd_on_rx_frame(const uint8_t data[8])
{
    SerialArm_joints_formated_t decoded;
    arm_joints_decode(data, &decoded);

    uint32_t now = HAL_GetTick();
    if (decoded.state == 0) {
        g_q_cmd[1] = arm_i16_to_angle(decoded.joint14);
        g_q_cmd[2] = arm_i16_to_angle(decoded.joint25);
        g_q_cmd[3] = arm_i16_to_angle(decoded.joint36);
        g_q_cmd_state_tick[0] = now;
        g_q_cmd_valid_mask |= 0x01;
    }
    else if (decoded.state == 1) {
        g_q_cmd[4] = arm_i16_to_angle(decoded.joint14);
        g_q_cmd[5] = arm_i16_to_angle(decoded.joint25);
        g_q_cmd[6] = arm_i16_to_angle(decoded.joint36);
        g_q_cmd_state_tick[1] = now;
        g_q_cmd_valid_mask |= 0x02;
    }
}

void arm_q_cmd_get(fp32 out_q[7])
{
    memcpy(out_q, g_q_cmd, sizeof(g_q_cmd));
}

uint8_t arm_q_cmd_is_available(void)
{
    if (g_q_cmd_valid_mask != 0x03)
        return 0;

    uint32_t t0 = g_q_cmd_state_tick[0];
    uint32_t t1 = g_q_cmd_state_tick[1];
    uint32_t dt = (t0 > t1) ? (t0 - t1) : (t1 - t0);
    if (dt > ARM_Q_CMD_ASSEMBLE_MAX_DT_MS) {
        g_q_cmd_valid_mask = 0;
        return 0;
    }
    return 1;
}

uint8_t arm_q_cmd_is_fresh(uint32_t timeout_ms)
{
    uint32_t last = g_q_cmd_state_tick[0] > g_q_cmd_state_tick[1]
                        ? g_q_cmd_state_tick[0]
                        : g_q_cmd_state_tick[1];
    if (last == 0)
        return 0;
    return (HAL_GetTick() - last) <= timeout_ms;
}

void arm_q_cmd_clear_available(void)
{
    g_q_cmd_valid_mask = 0;
}
