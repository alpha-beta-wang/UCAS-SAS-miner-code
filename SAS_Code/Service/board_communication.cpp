#include "board_communication.h"

extern CAN_HandleTypeDef hcan1;

// 全局双板通讯链路对象
static CanLink arm_board_link;
static CanLink gimbal_chassis_board_link;

// 数据缓冲
static betweenTwoSTM_t arm_tx_data;
static betweenTwoSTM_t gimbal_rx_data;

/**
 * @brief 打包双板通讯数据
 */
void pack_board_comm_data(void* data, CanFrame* frames, uint8_t* count)
{
    betweenTwoSTM_t* msg = (betweenTwoSTM_t*)data;
    
    if (msg == NULL || frames == NULL || count == NULL) {
        *count = 0;
        return;
    }
    
    // 第一帧 (0x2FF): 机器人模式、开关、键盘值等
    frames[0].id = CAN_G_STM1_CAN_ID;
    frames[0].len = 8;
    frames[0].data[0] = msg->robotMode;
    frames[0].data[1] = msg->switch_A;
    frames[0].data[2] = msg->switch_B;
    frames[0].data[3] = (uint8_t)(msg->keyboard_value >> 8);
    frames[0].data[4] = (uint8_t)(msg->keyboard_value & 0xFF);
    frames[0].data[5] = msg->chassisOrArm;
    frames[0].data[6] = msg->whetherKeyChange;
    frames[0].data[7] = 0;
    
    // 第二帧 (0x2FE): 遥控器通道值
    frames[1].id = CAN_G_STM2_CAN_ID;
    frames[1].len = 8;
    frames[1].data[0] = (uint8_t)(msg->rc_ch[0] >> 8);
    frames[1].data[1] = (uint8_t)(msg->rc_ch[0] & 0xFF);
    frames[1].data[2] = (uint8_t)(msg->rc_ch[1] >> 8);
    frames[1].data[3] = (uint8_t)(msg->rc_ch[1] & 0xFF);
    frames[1].data[4] = (uint8_t)(msg->rc_ch[2] >> 8);
    frames[1].data[5] = (uint8_t)(msg->rc_ch[2] & 0xFF);
    frames[1].data[6] = (uint8_t)(msg->rc_ch[3] >> 8);
    frames[1].data[7] = (uint8_t)(msg->rc_ch[3] & 0xFF);
    
    // 第三帧 (0x2FD): 鼠标数据
    frames[2].id = CAN_G_STM3_CAN_ID;
    frames[2].len = 8;
    frames[2].data[0] = (uint8_t)(msg->mouseX >> 8);
    frames[2].data[1] = (uint8_t)(msg->mouseX & 0xFF);
    frames[2].data[2] = (uint8_t)(msg->mouseY >> 8);
    frames[2].data[3] = (uint8_t)(msg->mouseY & 0xFF);
    frames[2].data[4] = 0;
    frames[2].data[5] = 0;
    frames[2].data[6] = 0;
    frames[2].data[7] = 0;

    // 第四帧 (0x2FA): 官方遥控器控制状态
    frames[3].id = CAN_G_STM4_CAN_ID;
    frames[3].len = 8;
    frames[3].data[0] = msg->official_has_control;
    frames[3].data[1] = msg->official_switch_position;
    frames[3].data[2] = (uint8_t)(msg->official_speed_scale >> 8);
    frames[3].data[3] = (uint8_t)(msg->official_speed_scale & 0xFF);
    frames[3].data[4] = msg->official_chassis_mode;
    frames[3].data[5] = msg->official_custom_button_left_down;
    frames[3].data[6] = msg->official_custom_button_right_down;
    frames[3].data[7] = 0;

    // 第五帧 (0x2FB): 官方遥控器通道值
    frames[4].id = CAN_G_STM5_CAN_ID;
    frames[4].len = 8;
    frames[4].data[0] = (uint8_t)(msg->official_rc_ch[0] >> 8);
    frames[4].data[1] = (uint8_t)(msg->official_rc_ch[0] & 0xFF);
    frames[4].data[2] = (uint8_t)(msg->official_rc_ch[1] >> 8);
    frames[4].data[3] = (uint8_t)(msg->official_rc_ch[1] & 0xFF);
    frames[4].data[4] = (uint8_t)(msg->official_rc_ch[2] >> 8);
    frames[4].data[5] = (uint8_t)(msg->official_rc_ch[2] & 0xFF);
    frames[4].data[6] = (uint8_t)(msg->official_rc_ch[3] >> 8);
    frames[4].data[7] = (uint8_t)(msg->official_rc_ch[3] & 0xFF);

    *count = BOARD_COMM_FRAME_COUNT;
}

/**
 * @brief 解包双板通讯数据
 */
void unpack_board_comm_data(CanFrame* frame, void* data)
{
    betweenTwoSTM_t* msg = (betweenTwoSTM_t*)data;
    
    if (msg == NULL || frame == NULL) {
        return;
    }
    
    switch (frame->id) {
        case CAN_G_STM1_CAN_ID:  // 0x2FF
        {
            msg->robotMode = frame->data[0];
            msg->switch_A = frame->data[1];
            msg->switch_B = frame->data[2];
            msg->keyboard_value = (uint16_t)((frame->data[3] << 8) | frame->data[4]);
            msg->chassisOrArm = frame->data[5];
            msg->whetherKeyChange = frame->data[6];
            break;
        }
        
        case CAN_G_STM2_CAN_ID:  // 0x2FE
        {
            msg->rc_ch[0] = (int16_t)((frame->data[0] << 8) | frame->data[1]);
            msg->rc_ch[1] = (int16_t)((frame->data[2] << 8) | frame->data[3]);
            msg->rc_ch[2] = (int16_t)((frame->data[4] << 8) | frame->data[5]);
            msg->rc_ch[3] = (int16_t)((frame->data[6] << 8) | frame->data[7]);
            break;
        }
        
        case CAN_G_STM3_CAN_ID:  // 0x2FD
        {
            msg->mouseX = (int16_t)((frame->data[0] << 8) | frame->data[1]);
            msg->mouseY = (int16_t)((frame->data[2] << 8) | frame->data[3]);
            break;
        }

        case CAN_G_STM4_CAN_ID:  // 0x2FC
        {
            msg->official_has_control = frame->data[0];
            msg->official_switch_position = frame->data[1];
            msg->official_speed_scale = (uint16_t)((frame->data[2] << 8) | frame->data[3]);
            msg->official_chassis_mode = frame->data[4];
            msg->official_custom_button_left_down = frame->data[5];
            msg->official_custom_button_right_down = frame->data[6];
            break;
        }

        case CAN_G_STM5_CAN_ID:  // 0x2FB
        {
            msg->official_rc_ch[0] = (int16_t)((frame->data[0] << 8) | frame->data[1]);
            msg->official_rc_ch[1] = (int16_t)((frame->data[2] << 8) | frame->data[3]);
            msg->official_rc_ch[2] = (int16_t)((frame->data[4] << 8) | frame->data[5]);
            msg->official_rc_ch[3] = (int16_t)((frame->data[6] << 8) | frame->data[7]);
            break;
        }

        default:
            break;
    }
}

/**
 * @brief 初始化发送端双板通讯链路
 */
CanLink* init_arm_board_link(void)
{
    uint16_t tx_ids[BOARD_COMM_FRAME_COUNT] = {
        CAN_G_STM1_CAN_ID,
        CAN_G_STM2_CAN_ID,
        CAN_G_STM3_CAN_ID,
        CAN_G_STM4_CAN_ID,
        CAN_G_STM5_CAN_ID,
    };

    if (!arm_board_link.init(&hcan1, tx_ids, BOARD_COMM_FRAME_COUNT)) {
        return NULL;
    }

    arm_board_link.setPackCallback(pack_board_comm_data);
    memset(&arm_tx_data, 0, sizeof(arm_tx_data));
    return &arm_board_link;
}

CanLink *init_gimbal_chassis_board_link(void)
{
    // 配置发送ID列表（机械臂板发送 5 个 ID 的数据
    uint16_t tx_ids[BOARD_COMM_FRAME_COUNT] = {
        CAN_G_STM1_CAN_ID,
        CAN_G_STM2_CAN_ID,
        CAN_G_STM3_CAN_ID,
        CAN_G_STM4_CAN_ID,
        CAN_G_STM5_CAN_ID,
    };

    // 初始化链路
    if (!gimbal_chassis_board_link.init(&hcan1, tx_ids, BOARD_COMM_FRAME_COUNT)) {
        return NULL;
    }
    
    // 设置解包函数（接收时使用）
    gimbal_chassis_board_link.setUnpackCallback(unpack_board_comm_data);
    
    // 设置接收缓冲区
    gimbal_chassis_board_link.setRxBuffer(&gimbal_rx_data);
    
    // 清空接收缓冲
    memset(&gimbal_rx_data, 0, sizeof(gimbal_rx_data));
    
    return &gimbal_chassis_board_link;
}

/**
 * @brief 发送双板通讯数据（发送端调用
 */
bool send_board_comm_data(betweenTwoSTM_t* data)
{
    if (data == NULL || !arm_board_link.isInitialized()) {
        return false;
    }
    
    return arm_board_link.send(data);
}

/**
 * @brief 获取收到的双板通讯数据指针
 */
betweenTwoSTM_t* get_board_comm_rx_data(void)
{
    return &gimbal_rx_data;
}
