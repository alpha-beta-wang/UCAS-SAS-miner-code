#ifndef BOARD_COMMUNICATION_H
#define BOARD_COMMUNICATION_H

#include <string.h>

#define BOARD_COMM_FRAME_COUNT 5

#ifdef __cplusplus
#include "can_link.h"
#include "service_can.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint8_t robotMode;
    uint8_t switch_A;
    uint8_t switch_B;
    int16_t rc_ch[4];
    uint16_t keyboard_value;
    uint8_t chassisOrArm;      // 用于键鼠信号的底盘与机械臂隔离
    uint8_t whetherKeyChange;  // 双板通讯的键鼠信号是否改变
    int16_t mouseX;
    int16_t mouseY;
    uint8_t official_has_control;
    uint8_t official_switch_position;
    uint16_t official_speed_scale;
    uint8_t official_chassis_mode;
    uint8_t official_custom_button_left_down;
    uint8_t official_custom_button_right_down;
    int16_t official_rc_ch[4];
} betweenTwoSTM_t;

#ifdef __cplusplus
}
#endif

#ifdef __cplusplus

/**
 * @brief 打包双板通讯数据（机械臂板发送）
 * 
 * 将 betweenTwoSTM_t 结构体打包成3个CAN帧：
 */
void pack_board_comm_data(void* data, CanFrame* frames, uint8_t* count);

/**
 * @brief 接收端解包双板通讯数据
 * 
 * 根据CAN帧ID解析数据到 betweenTwoSTM_t 结构体
 */
void unpack_board_comm_data(CanFrame* frame, void* data);

/**
 * @brief 初始化发送端双板通讯链
 * @return CanLink对象指针
 */
CanLink* init_arm_board_link(void);

/**
 * @brief 初始化接收板的双板通讯链路（数据同时用于云台和底盘）
 * @return CanLink对象指针
 */
CanLink* init_gimbal_chassis_board_link(void);

/**
 * @brief 发送双板通讯数据
 * @param data: betweenTwoSTM_t* 类型的发送数据
 * @return true: 发送成功, false: 发送失败
 */
bool send_board_comm_data(betweenTwoSTM_t* data);

/**
 * @brief 获取收到的双板通讯数据指针
 * @return betweenTwoSTM_t* 类型的接收数据指针
 */
betweenTwoSTM_t* get_board_comm_rx_data(void);

#endif  // __cplusplus

#endif  // BOARD_COMMUNICATION_H
