/**
  ******************************************************************************
  * @file    can_link.cpp
  * @brief   通用CAN设备通讯类实现
  * @author  Alpha
  * @date    2026-02-02
  ******************************************************************************
  */

#include "can_link.h"
#include <string.h>

CanLink::CanLink()
    : hcan(nullptr),
      frame_count(0),
      tx_buffer(nullptr),
      rx_buffer(nullptr),
      pack_func(nullptr),
      unpack_func(nullptr),
      initialized(false)
{
    memset(my_tx_ids, 0, sizeof(my_tx_ids));
}

bool CanLink::init(CAN_HandleTypeDef* _hcan, uint16_t* tx_ids, uint8_t count)
{
    // 参数检查
    if (_hcan == nullptr || tx_ids == nullptr || count == 0 || count > MAX_FRAMES_PER_LINK) {
        return false;
    }
    
    hcan = _hcan;
    frame_count = count;
    
    // 复制发送ID列表
    for (uint8_t i = 0; i < count; i++) {
        my_tx_ids[i] = tx_ids[i];
    }
    
    initialized = true;
    return true;
}

/**
 * @brief 设置打包回调函数
 */
void CanLink::setPackCallback(void (*pack)(void*, CanFrame*, uint8_t*))
{
    pack_func = pack;
}

/**
 * @brief 设置解包回调函数
 */
void CanLink::setUnpackCallback(void (*unpack)(CanFrame*, void*))
{
    unpack_func = unpack;
}

/**
 * @brief 设置接收数据缓冲区
 */
void CanLink::setRxBuffer(void* buffer)
{
    rx_buffer = buffer;
}

/**
 * @brief 发送数据
 */
bool CanLink::transmit(void* data)
{
    // 检查初始化状态和回调函数
    if (!initialized || pack_func == nullptr || data == nullptr) {
        return false;
    }
    
    // 准备帧缓冲区
    CanFrame frames[MAX_FRAMES_PER_LINK];
    uint8_t actual_count = 0;
    
    // 调用用户打包函数
    pack_func(data, frames, &actual_count);
    
    // 检查帧数量
    if (actual_count == 0 || actual_count > frame_count) {
        return false;
    }
    
    // 依次发送所有帧
    bool all_success = true;
    for (uint8_t i = 0; i < actual_count; i++) {
        if (CANx_SendData(hcan, frames[i]) != CAN_SUCCESS) {
            all_success = false;
            // 继续发送剩余帧，不中断
        }
    }
    
    return all_success;
}

/**
 * @brief CAN接收回调
 */
void CanLink::onRx(CanFrame* frame)
{
    // 检查回调函数
    if (unpack_func == nullptr || frame == nullptr) {
        return;
    }
    
    // 如果设置了接收缓冲区，解包到缓冲区
    if (rx_buffer != nullptr) {
        unpack_func(frame, rx_buffer);
    }
}

/**
 * @brief 获取接收缓冲区指针
 */
void* CanLink::getRxBuffer()
{
    return rx_buffer;
}

/**
 * @brief 检查是否已初始化
 */
bool CanLink::isInitialized() const
{
    return initialized;
}
