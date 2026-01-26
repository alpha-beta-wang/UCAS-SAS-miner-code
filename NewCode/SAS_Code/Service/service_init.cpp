#include "service_init.h"
#include "service_can.h"
#include "pid.h"

fp32 getSystemTimeSec(void)
{
    return HAL_GetTick() / 1000.0f;
}

void serviceInit(void)
{
    Control::Pid::initTimeFunc(getSystemTimeSec);
    serviceCanInit();
}