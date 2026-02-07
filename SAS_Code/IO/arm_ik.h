#ifndef ARM_IK_H
#define ARM_IK_H

#include "struct_typedef.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef INT8_MAX
#define INT8_MAX 127
#endif
#ifndef INT16_MAX
#define INT16_MAX 32767
#endif
#ifndef PI
#define PI 3.14159265358979323846f
#endif

// 位置量程（mm）
#define ARM_IK_POS_MAX_MM 700.0f

// q_cmd 组帧最大时间差（ms）
#define ARM_Q_CMD_ASSEMBLE_MAX_DT_MS 100u

typedef struct {
    fp32 x;     // mm
    fp32 y;     // mm
    fp32 z;     // mm
    fp32 roll;  // rad
    fp32 pitch; // rad
    fp32 yaw;   // rad
} ArmPose;

// 关节帧格式
typedef __packed struct {
    int8_t state;               // 0/1
    int8_t joint0_or_reserved;  // 预留
    int16_t joint14;
    int16_t joint25;
    int16_t joint36;
} SerialArm_joints_formated_t;

// 末端位姿帧格式
typedef __packed struct {
    int8_t x;    // mm 映射
    int8_t y;
    int8_t z;
    int8_t roll; // rad 映射
    int16_t pitch;
    int16_t yaw;
} SerialArm_pose_formated_t;

// 映射
int16_t arm_angle_to_i16(fp32 rad);
fp32 arm_i16_to_angle(int16_t v);
int8_t arm_angle_to_i8(fp32 rad);
fp32 arm_i8_to_angle(int8_t v);
int8_t arm_pos_mm_to_i8(fp32 mm);
fp32 arm_i8_to_pos_mm(int8_t v);

// 编解码
void arm_joints_encode(int8_t state, fp32 j14, fp32 j25, fp32 j36, uint8_t out[8]);
void arm_joints_decode(const uint8_t in[8], SerialArm_joints_formated_t *out);

void arm_pose_encode(const ArmPose *pose, uint8_t out[8]);
void arm_pose_decode(const uint8_t in[8], ArmPose *pose);

// q_cmd 组帧/缓存
void arm_q_cmd_on_rx_frame(const uint8_t data[8]);
void arm_q_cmd_get(fp32 out_q[7]);  // out_q[1..6]
uint8_t arm_q_cmd_is_available(void);
uint8_t arm_q_cmd_is_fresh(uint32_t timeout_ms);
void arm_q_cmd_clear_available(void);

#ifdef __cplusplus
}
#endif

#endif  // ARM_IK_H
