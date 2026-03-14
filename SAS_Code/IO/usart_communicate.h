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
    uint32_t update_tick;
    uint8_t is_valid;
} custom_controller_arm_cmd_t;

extern void nuc_control_init(void);
extern const remote_control_t *get_usart_remote_control_p(void);
extern const custom_controller_arm_cmd_t *get_custom_controller_arm_cmd_p(void);
extern uint8_t custom_controller_arm_cmd_is_fresh(uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif  // SAS_USART_COMMUNICATE_H
