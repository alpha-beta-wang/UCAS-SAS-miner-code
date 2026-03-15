#ifndef SAS_USART_COMMUNICATE_H
#define SAS_USART_COMMUNICATE_H

#include "debug_config.h"
#include "referee.h"
#include "robot_config.h"
#include "struct_typedef.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MESSAGE_START 'S'  // 开始标志
#define MESSAGE_END 'E'    // 结束标志

#define NUC_DATA_AVAILABLE 1
#define NUC_DATA_NOT_AVAILABLE 0

#define NUCINFO_FRAME_LENGTH 40
#define NUCINFO_RX_BUF_NUM 2 * NUCINFO_FRAME_LENGTH

#define CUSTOM_CONTROLLER_ARM_JOINT_COUNT 6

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
extern const custom_controller_arm_cmd_t *get_custom_controller_arm_cmd_p(void);
// 帧新鲜度：timeout_ms 内是否收到过自定义控制器帧
extern uint8_t custom_controller_arm_cmd_is_fresh(uint32_t timeout_ms);
// 内容新鲜度：timeout_ms 内控制内容（关节/夹爪/铰链）是否发生过变化
extern uint8_t custom_controller_arm_cmd_content_is_fresh(uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif  // SAS_USART_COMMUNICATE_H
