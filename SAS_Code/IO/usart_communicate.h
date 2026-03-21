#ifndef SAS_USART_COMMUNICATE_H
#define SAS_USART_COMMUNICATE_H

#include "debug_config.h"
#include "referee.h"
#include "robot_config.h"
#include "struct_typedef.h"

#ifdef __cplusplus
extern "C" {
#endif

// 接收缓冲区大小设定
#define USART1_INFO_FRAME_LENGTH 40 // 按经验设置，需足够容纳一帧数据
#define USART1_INFO_RX_BUF_NUM 2 * USART1_INFO_FRAME_LENGTH

#define CUSTOM_CONTROLLER_ARM_JOINT_COUNT 6
#define OFFICIAL_REMOTE_CHANNEL_COUNT 4

// 官方遥控器（图传接收端）数据结构
typedef struct
{
    int16_t ch[OFFICIAL_REMOTE_CHANNEL_COUNT];
    uint8_t switch_position;
    uint8_t pause_button_down;
    uint8_t custom_button_left_down;
    uint8_t custom_button_right_down;
    uint8_t trigger_button_down;
    uint16_t dial_value;
    uint16_t speed_scale_q100;
    uint32_t update_tick;
    uint8_t is_valid;
} official_remote_control_t;

typedef struct
{
    uint16_t joint_raw[CUSTOM_CONTROLLER_ARM_JOINT_COUNT];
    uint8_t gripper_signal;
    uint8_t hinge_signal;
    uint32_t update_tick;          // 最近收到自定义控制器帧的时间戳
    uint32_t content_update_tick;  // 最近一次“控制内容变化”的时间戳
    uint8_t is_valid;
} custom_controller_arm_cmd_t;

extern const remote_control_t *get_usart_remote_control_p(void);
extern const official_remote_control_t *get_official_remote_control_p(void);
extern const custom_controller_arm_cmd_t *get_custom_controller_arm_cmd_p(void);
extern uint8_t official_remote_is_fresh(uint32_t timeout_ms);
// 帧新鲜度：timeout_ms 内是否收到过自定义控制器帧
extern uint8_t custom_controller_arm_cmd_is_fresh(uint32_t timeout_ms);
// 内容新鲜度：timeout_ms 内控制内容（关节/夹爪/铰链）是否发生过变化
extern uint8_t custom_controller_arm_cmd_content_is_fresh(uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif  // SAS_USART_COMMUNICATE_H
