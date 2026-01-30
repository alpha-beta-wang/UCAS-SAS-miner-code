#include "CAN_receive.h"
#include "chassis_task.h"
#include "gimbal_task.h"
#include "robot_config.h"

typedef struct {
    int16_t chassisM3508Send;
    int16_t chassisM3508Rpm;
    int16_t shootM3508LSend;
    int16_t shootM3508LRpm;
    int16_t shootM3508RSend;
    int16_t shootM3508RRpm;
    int16_t triggerM2006Send;
    int16_t trigerM2006Rpm;
    int16_t yawGM6020Send;
    int16_t yawGM6020Rpm;
    int16_t pitchGM6020Send;
    int16_t pitchGM6020Rpm;
}NUC_MONITOR_t;

static NUC_MONITOR_t nuc_monitor;

void monitor_task(void const* pvParameters){
    osDelay(2000);
    while (1)
    {
        
    }
}

