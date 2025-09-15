#ifndef _SAS_SHOOT_H
#define _SAS_SHOOT_H
#include "robot_config.h"
#include "struct_typedef.h"
uint8_t  ui_get_fric_state(void);
void shoot_task(void const *pvParameters);
void shoot_trigger_monitor(void const *pvParameters);

const int16_t *get_trigger_current_p(void);
static uint8_t whether_nowSwitchSpeed_is_zero(void);
#endif
