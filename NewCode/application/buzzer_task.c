/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       buzzer_task.c/h
  * @brief      buzzer warning task.蜂鸣器报警任务
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Nov-11-2019     RM              1. done
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#include "buzzer_task.h"
#include "main.h"
#include "cmsis_os.h"
#include "bsp_buzzer.h"
#include "detect_task.h"

/**
  * @brief          buzzer_task
  * @param[in]      pvParameters: NULL
  * @retval         none
  */
/**
  * @brief          buzzer_task
  * @param[in]      pvParameters: NULL
  * @retval         none
  */
void buzzer_task(void const * argument)
{
    while(1)
    {
      buzzer_on(1,3000);
      osDelay(100);
      buzzer_off();
      osDelay(1000);
    }
}

