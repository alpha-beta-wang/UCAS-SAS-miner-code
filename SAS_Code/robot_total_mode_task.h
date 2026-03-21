#ifndef SAS_ROBOT_TOTAL_MODE_TASK_H
#define SAS_ROBOT_TOTAL_MODE_TASK_H
#include "struct_typedef.h"

#ifdef __cplusplus
extern "C" {
#endif

enum robotState_e {
    ROBOT_STATE_POWERLESS,  // 无力模式
    ROBOT_STATE_COMMON,     // 普通车模式
    ROBOT_STATE_AUTO,       // 自动模式
    ROBOT_STATE_SPINNER,    // 小陀螺模式
};

enum officialRemoteSwitch_e {
    OFFICIAL_REMOTE_SWITCH_C = 0,
    OFFICIAL_REMOTE_SWITCH_N = 1,
    OFFICIAL_REMOTE_SWITCH_S = 2,
};

enum officialRemoteArmMode_e {
    OFFICIAL_REMOTE_ARM_MODE_DIRECTION = 0,
    OFFICIAL_REMOTE_ARM_MODE_ORIENTATION = 1,
};

enum officialRemoteChassisMode_e {
    OFFICIAL_REMOTE_CHASSIS_MODE_TRANSLATE = 0,
    OFFICIAL_REMOTE_CHASSIS_MODE_ROTATE = 1,
};

void robot_total_mode_task(void const *pvParameters);
int8_t robot_is_auxiliaryTarget(void);
uint8_t *get_robot_present_mode(void);
uint8_t key_has_changed(void);
uint8_t official_remote_has_control(void);
uint8_t official_remote_get_arm_mode(void);
uint8_t official_remote_get_chassis_mode(void);
uint8_t official_remote_get_gripper_toggle_state(void);

#ifdef __cplusplus
}
#endif

#endif  // SAS_ROBOT_TOTAL_MODE_TASK_H
