/**
  ******************************************************************************
  * @file    can_link.h
  * @brief   通用CAN设备通讯类，支持多帧发送和自定义数据格式
  * @author  Alpha
  * @date    2026-02-02
  ******************************************************************************
  * @note
  *   - 基于SASML的drv_can组件实现
  *   - 通过回调函数实现数据打包/解包，完全解耦数据格式
  *   - 支持一对多的多帧通讯(一次发送可以发送多个CAN帧)
  *   - 可用于任何基于CAN总线的设备通讯（电机、传感器、双板等）
  *   
  * @usage
  *   1. 实例化 CanLink 对象
  *   2. 调用 init() 初始化CAN总线和发送ID列表
  *   3. 使用 setPackCallback() 和 setUnpackCallback() 设置数据处理函数
 *   4. 调用 send() 发送数据
  *   5. 在CAN接收回调中调用 onRx() 处理接收数据
  ******************************************************************************
  */

#ifndef CAN_LINK_H
#define CAN_LINK_H

#ifdef __cplusplus
extern "C" {
#endif

#include "drv_can.h"
#include "main.h"
#include "cmsis_os.h"
#include "struct_typedef.h"

#ifdef __cplusplus
}
#endif

#ifdef __cplusplus

/* 最大支持的帧数量 */
#ifndef MAX_FRAMES_PER_LINK
#define MAX_FRAMES_PER_LINK 8
#endif

/**
 * @brief 通用CAN设备通讯链路类
 * 
 * 提供一个通用的CAN设备通讯框架，通过回调函数机制实现：
 * - 数据格式与传输层解耦
 * - 支持多帧发送（一次send可发送多个CAN帧
 * - 灵活的打包/解包逻辑
 * - 适用于电机、传感器、双板通讯等各种CAN设备
 */
class CanLink {
private:
    CAN_HandleTypeDef* hcan;
    uint16_t my_tx_ids[MAX_FRAMES_PER_LINK]; // 发送ID列表（支持多帧）
    uint8_t frame_count; // 配置的帧数量
    
    // 用户数据缓冲区指针（可选，用于存储最后收到的数据）
    void* tx_buffer;
    void* rx_buffer;
    
    // 用户提供的打包函数：将用户数据打包成多个CAN帧
    // @param data: 用户数据指针
    // @param frames: 输出的CAN帧数组
    // @param count: 输出的实际帧数量
    void (*pack_func)(void* data, CanFrame* frames, uint8_t* count);
    
    // 用户提供的解包函数：从单个CAN帧解析数据到用户缓冲区
    // @param frame: 接收到的CAN帧
    // @param data: 用户数据缓冲区指针
    void (*unpack_func)(CanFrame* frame, void* data);
    
    bool initialized;  // 初始化标志

public:

    CanLink();
    
    /**
     * @brief 初始化CAN设备通讯链路
     * @param _hcan: CAN总线句柄指针
     * @param tx_ids: 发送ID数组指针
     * @param count: 发送ID数量（最多MAX_FRAMES_PER_LINK个）
     * @return true: 初始化成功, false: 参数错误
     */
    bool init(CAN_HandleTypeDef* _hcan, uint16_t* tx_ids, uint8_t count);
    
    /**
     * @brief 设置数据打包回调函数
     * @param pack: 打包函数指针
     */
    void setPackCallback(void (*pack)(void*, CanFrame*, uint8_t*));
    
    /**
     * @brief 设置数据解包回调函数
     * @param unpack: 解包函数指针
     */
    void setUnpackCallback(void (*unpack)(CanFrame*, void*));
    
    /**
     * @brief 设置接收数据缓冲区
     * @param buffer: 用户数据缓冲区指针
     * @note 可选功能，用于存储最后接收的数据
     */
    void setRxBuffer(void* buffer);
    
    /**
     * @brief 发送数据
     * @param data: 用户数据指针，将通过pack_func打包成CAN帧
     * @return true: 发送成功, false: 未初始化或发送失败
     * @note 会调用pack_func将数据打包成多帧，然后依次发送
     */
    bool send(void* data);
    
    /**
     * @brief CAN接收回调（在CAN中断或接收任务中调用）
     * @param frame: 接收到的CAN帧
     * @note 如果设置了rx_buffer，会将解包后的数据存入缓冲区
     */
    void onRx(CanFrame* frame);
    
    /**
     * @brief 获取接收缓冲区指针
     * @return 接收缓冲区指针（如果已设置）
     */
    void* getRxBuffer();
    
    /**
     * @brief 检查是否已初始化
     * @return true: 已初始化, false: 未初始化
     */
    bool isInitialized() const;
};

#endif  // __cplusplus

#endif  // CAN_LINK_H
