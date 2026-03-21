#include "main.h"
#include "usart_communicate.h"
#include "robot_total_mode_task.h"
#include "struct_typedef.h"
#include "detect_task.h"
#include "OLED.h"
#include "cmsis_os.h"
#include "string.h"
#include "bsp_usart.h"
#include "referee.h"   
#include "CRC8_CRC16.h"
#include "robot_config.h"

//***************任务相关宏定义***************************//
#define ROBOT_NUC_TASK_INIT_TIME 1000  // 1000ms初始化
#define ROBOT_NUC_TASK_TIME 100  // 100ms执行一次

//***************全局变量*******************************//
extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart1_rx;
static uint8_t nucinfo_rx_buf[2][USART1_INFO_RX_BUF_NUM]; //防止DMA传输越界
static remote_control_t remote_control; //裁判系统图传链路
static custom_robot_data_t custom_robot_p;
static custom_controller_arm_cmd_t custom_controller_arm_cmd;
static official_remote_control_t official_remote_control;

#define UART1_REMOTE_FRAME_HEADER_0 0xA9u
#define UART1_REMOTE_FRAME_HEADER_1 0x53u
#define UART1_REMOTE_FRAME_LENGTH   21u

void USART_com_init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num)
{
    //enable the DMA transfer for the receiver request
    //使能DMA串口接收
    SET_BIT(huart1.Instance->CR3, USART_CR3_DMAR);

    //enalbe idle interrupt
    //使能空闲中断
    __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);

    //disable DMA
    //失效DMA
    __HAL_DMA_DISABLE(&hdma_usart1_rx);
    while(hdma_usart1_rx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_usart1_rx);
    }

    hdma_usart1_rx.Instance->PAR = (uint32_t) & (USART1->DR);
    //memory buffer 1
    //内存缓冲区1
    hdma_usart1_rx.Instance->M0AR = (uint32_t)(rx1_buf);
    //memory buffer 2
    //内存缓冲区2
    hdma_usart1_rx.Instance->M1AR = (uint32_t)(rx2_buf);
    //data length
    //数据长度
    hdma_usart1_rx.Instance->NDTR = dma_buf_num;
    //enable double memory buffer
    //使能双缓冲区
    SET_BIT(hdma_usart1_rx.Instance->CR, DMA_SxCR_DBM);

    //enable DMA
    //使能DMA
    __HAL_DMA_ENABLE(&hdma_usart1_rx);

}

// 提供高层次封装
void usart_control_init(void)
{
    USART_com_init(nucinfo_rx_buf[0], nucinfo_rx_buf[1], USART1_INFO_RX_BUF_NUM);
}

//图传链路串口中断

/// @brief 用于从大端字节序的 payload 中解析出一个 uint16_t 数值
static uint16_t unpack_u16_be(const uint8_t *data)
{
    return ((uint16_t)data[0] << 8) | data[1];
}

static uint32_t extract_unsigned_bits(const uint8_t *buf, uint16_t bit_offset, uint8_t bit_width)
{
    uint8_t bit_index = 0;
    uint32_t value = 0;

    if (buf == NULL || bit_width == 0u || bit_width > 32u)
    {
        return 0u;
    }

    for (bit_index = 0; bit_index < bit_width; bit_index++)
    {
        const uint16_t absolute_bit = bit_offset + bit_index;
        const uint8_t byte_value = buf[absolute_bit / 8u];
        const uint8_t bit_value = (byte_value >> (absolute_bit % 8u)) & 0x01u;
        value |= ((uint32_t)bit_value << bit_index);
    }

    return value;
}

static int32_t extract_signed_bits(const uint8_t *buf, uint16_t bit_offset, uint8_t bit_width)
{
    uint32_t value = extract_unsigned_bits(buf, bit_offset, bit_width);

    if (bit_width == 0u || bit_width >= 32u)
    {
        return (int32_t)value;
    }

    if ((value & (1u << (bit_width - 1u))) != 0u)
    {
        value |= (~0u << bit_width);
    }

    return (int32_t)value;
}

// 将官方遥控器的通道值从原始的 11 位无符号整数映射到以 0 为中心的 int16_t 范围
static int16_t map_official_remote_channel(uint16_t raw)
{
    int32_t centered = (int32_t)raw - (int32_t)RC_CH_VALUE_OFFSET;

    return (int16_t)centered;
}

// 将官方遥控器的拨轮值从原始的 11 位无符号整数映射到 50~150 
static uint16_t map_official_remote_speed_scale_q100(uint16_t dial_raw)
{
    uint32_t clamped = dial_raw;
    const uint32_t dial_span = (uint32_t)RC_CH_VALUE_MAX - (uint32_t)RC_CH_VALUE_MIN;

    if (clamped < RC_CH_VALUE_MIN)
    {
        clamped = RC_CH_VALUE_MIN;
    }
    else if (clamped > RC_CH_VALUE_MAX)
    {
        clamped = RC_CH_VALUE_MAX;
    }

    return (uint16_t)(50 + ((clamped - RC_CH_VALUE_MIN) * 100) / dial_span);
}

// 更新官方遥控器状态
static void update_official_remote_control_state(const remote_control_t *decoded)
{
    if (decoded == NULL)
    {
        return;
    }

    official_remote_control.ch[HANDLE_RIGHT_LR] = map_official_remote_channel(decoded->ch[0]);
    official_remote_control.ch[HANDLE_RIGHT_BF] = map_official_remote_channel(decoded->ch[1]);
    official_remote_control.ch[HANDLE_LEFT_LR] = map_official_remote_channel(decoded->ch[3]);
    official_remote_control.ch[HANDLE_LEFT_BF] = map_official_remote_channel(decoded->ch[2]);
    official_remote_control.switch_position = decoded->switch_position;
    official_remote_control.pause_button_down = decoded->pause_button_down;
    official_remote_control.custom_button_left_down = decoded->custom_button_left_down;
    official_remote_control.custom_button_right_down = decoded->custom_button_right_down;
    official_remote_control.trigger_button_down = decoded->trigger_button_down;
    official_remote_control.dial_value = decoded->dial_value;
    official_remote_control.speed_scale_q100 = map_official_remote_speed_scale_q100(decoded->dial_value);
    official_remote_control.update_tick = HAL_GetTick();
    official_remote_control.is_valid = 1;
}

static uint8_t decode_remote_control_frame(const uint8_t *frame, uint16_t frame_len, remote_control_t *decoded)
{
    remote_control_t temp = {0};

    if (frame == NULL || decoded == NULL)
    {
        return 0u;
    }

    if (frame_len != UART1_REMOTE_FRAME_LENGTH)
    {
        return 0u;
    }

    if (frame[0] != UART1_REMOTE_FRAME_HEADER_0 || frame[1] != UART1_REMOTE_FRAME_HEADER_1)
    {
        return 0u;
    }

    if (verify_CRC16_check_sum((uint8_t *)frame, frame_len) == 0u)
    {
        return 0u;
    }

    temp.ch[0] = (uint16_t)extract_unsigned_bits(frame, 16u, 11u);
    temp.ch[1] = (uint16_t)extract_unsigned_bits(frame, 27u, 11u);
    temp.ch[2] = (uint16_t)extract_unsigned_bits(frame, 38u, 11u);
    temp.ch[3] = (uint16_t)extract_unsigned_bits(frame, 49u, 11u);
    temp.switch_position = (uint8_t)extract_unsigned_bits(frame, 60u, 2u);
    temp.pause_button_down = (uint8_t)extract_unsigned_bits(frame, 62u, 1u);
    temp.custom_button_left_down = (uint8_t)extract_unsigned_bits(frame, 63u, 1u);
    temp.custom_button_right_down = (uint8_t)extract_unsigned_bits(frame, 64u, 1u);
    temp.dial_value = (uint16_t)extract_unsigned_bits(frame, 65u, 11u);
    temp.trigger_button_down = (uint8_t)extract_unsigned_bits(frame, 76u, 1u);
    temp.mouse_x = (int16_t)extract_signed_bits(frame, 80u, 16u);
    temp.mouse_y = (int16_t)extract_signed_bits(frame, 96u, 16u);
    temp.mouse_z = (int16_t)extract_signed_bits(frame, 112u, 16u);
    temp.left_button_down = (uint8_t)(extract_unsigned_bits(frame, 128u, 2u) != 0u);
    temp.right_button_down = (uint8_t)(extract_unsigned_bits(frame, 130u, 2u) != 0u);
    temp.mouse_middle_button_down = (uint8_t)(extract_unsigned_bits(frame, 132u, 2u) != 0u);
    temp.keyboard_value = (uint16_t)extract_unsigned_bits(frame, 136u, 16u);

    *decoded = temp;

    update_official_remote_control_state(&temp);

    return 1u;
}

/// @brief 解析自定义控制器命令 
static void update_custom_controller_arm_cmd(void)
{
    uint8_t i = 0;
    uint8_t changed = 0;
    custom_controller_arm_cmd_t new_cmd = {0};
    const uint32_t now_tick = HAL_GetTick();

    // 先解包到临时结构，后续与上一帧内容做比较
    for (i = 0; i < CUSTOM_CONTROLLER_ARM_JOINT_COUNT; i++) {
        new_cmd.joint_raw[i] = unpack_u16_be(&custom_robot_p.data[i * 2]);
    }
    new_cmd.gripper_signal = custom_robot_p.data[12];
    new_cmd.hinge_signal = custom_robot_p.data[13];

    // 首帧直接认为“有变化”
    if (!custom_controller_arm_cmd.is_valid) {
        changed = 1;
    } else {
        for (i = 0; i < CUSTOM_CONTROLLER_ARM_JOINT_COUNT; i++) {
            if (new_cmd.joint_raw[i] != custom_controller_arm_cmd.joint_raw[i]) {
                changed = 1;
                break;
            }
        }
        if ((!changed) && (new_cmd.gripper_signal != custom_controller_arm_cmd.gripper_signal)) {
            changed = 1;
        }
        if ((!changed) && (new_cmd.hinge_signal != custom_controller_arm_cmd.hinge_signal)) {
            changed = 1;
        }
    }

    // 覆盖最新值
    for (i = 0; i < CUSTOM_CONTROLLER_ARM_JOINT_COUNT; i++) {
        custom_controller_arm_cmd.joint_raw[i] = new_cmd.joint_raw[i];
    }
    custom_controller_arm_cmd.gripper_signal = new_cmd.gripper_signal;
    custom_controller_arm_cmd.hinge_signal = new_cmd.hinge_signal;
    custom_controller_arm_cmd.is_valid = 1;

    // 只要收到帧就更新“帧新鲜度”
    custom_controller_arm_cmd.update_tick = now_tick;

    // 仅在“内容变化”时刷新“内容新鲜度”；持续发同一内容不会续期
    if (changed) {
        custom_controller_arm_cmd.content_update_tick = now_tick;
    }
}

/// @brief 根据 cmd_id 分发处理裁判系统图传链路单帧 payload
/// @param cmd_id     协议命令 ID
/// @param payload    payload 数据指针（已通过 CRC 校验
/// @param payload_len payload 字节长度
static void process_referee_imaTr_cmd(uint16_t cmd_id, const uint8_t *payload, uint16_t payload_len)
{
    switch (cmd_id) {
        case CUSTOM_ROBOT_CMD_ID:
        {
            if (payload_len < sizeof(custom_robot_p)) {
                return;
            }

            memcpy(&custom_robot_p, payload, sizeof(custom_robot_p));
            update_custom_controller_arm_cmd();
            detect_hook(REFEREE_CONTROL_TOE);
        }
        break;

        default:
        {
            break;
        }
    }
}

/// @brief  扫描裁判系统图传链路接收缓冲区，处理完整的IMATr协议帧，每次 DMA 中断被调用
/// @param rx_buf 接收缓冲区指针
/// @param rx_len 接收数据长度
static void process_referee_imaTr_rx_buffer(uint8_t *rx_buf, uint16_t rx_len)
{
    uint16_t offset = 0;

    // 循环条件：当前 offset 开始，缓冲区剩余字节数还能放得下一帧的最小骨架（帧头(HEADER) + 命令ID(CMD) + 尾部CRC16
    // 注意：payload 长度不固定，无法纳入循环条件中；但帧头中包含 payload 长度信息，在解析到帧头时会进行完整性校验
    // 循环退出情况：
    // 1. 恰好缓冲区最后一字节为一帧末尾，该帧处理结束后 offset 指向缓冲区末尾，剩余 0 字节，退出
    // 2. 正常处理完所有帧后，缓冲区末尾只剩几个字节（可能是下一帧的开头被截断，剩余部分在下一次 DMA 中断里），这几个字节连帧头都放不下，丢弃该段内容，循环退出，等待下次中断
    // 3. 接收了大量坏数据/噪声数据，缓冲区内没有合法帧，每次都 offset++ 往后找 0xA5，最终 offset 推到了接近末尾，剩余字节不足以构成最小帧，循环退出丢弃这段数据
    while (offset < rx_len) {
        frame_header_struct_t header;
        uint16_t cmd_id = 0;
        uint16_t frame_len = 0;
        uint16_t payload_len = 0;
        uint16_t index = 0;

        // 优先解析键鼠控制帧：A9 53 + 21字节固定长度
        if ((offset + UART1_REMOTE_FRAME_LENGTH) <= rx_len &&
            rx_buf[offset] == UART1_REMOTE_FRAME_HEADER_0 &&
            rx_buf[offset + 1u] == UART1_REMOTE_FRAME_HEADER_1)
        {
            if (decode_remote_control_frame(rx_buf + offset, UART1_REMOTE_FRAME_LENGTH, &remote_control))
            {
                detect_hook(REFEREE_CONTROL_TOE);
#ifdef LED_USART
                aRGB_led_show(0xFF00FF00);
#endif
                offset += UART1_REMOTE_FRAME_LENGTH;
                continue;
            }

            offset++;
            continue;
        }

        if ((offset + REF_PROTOCOL_HEADER_SIZE + REF_PROTOCOL_CMD_SIZE + REF_PROTOCOL_CRC16_SIZE) > rx_len) {
            break;
        }

        if (rx_buf[offset] != HEADER_SOF) {
            offset++;
            continue;
        }
         
        // 扫描到起始符时开始解析帧头
        memcpy(&header, rx_buf + offset, sizeof(header));

        // 帧头 CRC8 校验：防止恰好在噪声字节上遇到 0xA5 的误判
        if (!verify_CRC8_check_sum(rx_buf + offset, REF_PROTOCOL_HEADER_SIZE)) {
            offset++;
            continue;
        }

        // 计算完整帧长：帧头 + CMD字段 + payload + CRC16尾
        frame_len = REF_PROTOCOL_HEADER_SIZE + REF_PROTOCOL_CMD_SIZE + header.data_length + REF_PROTOCOL_CRC16_SIZE;
        // frame_len == 0 防御 data_length 溢出导致的回绕
        // offset + frame_len > rx_len 说明本帧数据在本次 DMA 缓冲区内不完整，丢弃
        if ((frame_len == 0) || (offset + frame_len > rx_len)) {
            offset++;
            continue;
        }

        // 整帧 CRC16 校验：确认 payload 数据完整无误
        if (!verify_CRC16_check_sum(rx_buf + offset, frame_len)) {
            offset++;
            continue;
        }

        // 跳过帧头，读取 2 字节 CMD ID（小端，直接 memcpy
        index = offset + REF_PROTOCOL_HEADER_SIZE;
        memcpy(&cmd_id, rx_buf + index, sizeof(cmd_id));
        index += sizeof(cmd_id);   // index 此时指向 payload 起始位置

        // 根据 cmd_id 分发处理，payload 紧跟在 CMD ID 之后
        payload_len = header.data_length;
        process_referee_imaTr_cmd(cmd_id, rx_buf + index, payload_len);

        // 成功解析一帧，offset 跳到下一帧起始位置
        offset += frame_len;
    }
}

/// @brief USART1 中断处理函数
/// @note  处理两类中断：
///        - RXNE：接收寄存器非空，仅清除标志位
///        - IDLE：总线空闲，说明一帧数据接收完毕；
///          根据 DMA 双缓冲当前目标（CT 位）判断本次数据在 buf[0] 还是 buf[1]
///          计算实际接收长度后切换缓冲区并重启 DMA，再解析协议帧
void USART1_IRQHandler(void)
{
    #ifdef LED_USART
    // aRGB_led_show(0xFFFF0000);
    #endif
    if(huart1.Instance->SR & UART_FLAG_RXNE)//接收到数据//接受中断
    {
        __HAL_UART_CLEAR_PEFLAG(&huart1);
    }
    else if(USART1->SR & UART_FLAG_IDLE)//空闲中断
    {
       static uint16_t this_time_rx_len = 0;

        __HAL_UART_CLEAR_PEFLAG(&huart1);

        if ((hdma_usart1_rx.Instance->CR & DMA_SxCR_CT) == RESET)
        {
            /* Current memory buffer used is Memory 0 */
    
            //disable DMA
            //失效DMA
            __HAL_DMA_DISABLE(&hdma_usart1_rx);

            //get receive data length, length = set_data_length - remain_length
            //获取接收数据长度,长度 = 设定长度 - 剩余长度
            this_time_rx_len = USART1_INFO_RX_BUF_NUM- hdma_usart1_rx.Instance->NDTR;

            //reset set_data_lenght
            //重新设定数据长度
            hdma_usart1_rx.Instance->NDTR = USART1_INFO_RX_BUF_NUM;

            //set memory buffer 1
            //设定缓冲??1
            hdma_usart1_rx.Instance->CR |= DMA_SxCR_CT;
            
            //enable DMA
            //使能DMA
            __HAL_DMA_ENABLE(&hdma_usart1_rx);
            process_referee_imaTr_rx_buffer(nucinfo_rx_buf[0], this_time_rx_len);
        }
        else
        {
            /* Current memory buffer used is Memory 1 */
            //disable DMA
            //失效DMA
            __HAL_DMA_DISABLE(&hdma_usart1_rx);

            //get receive data length, lengh = set_data_length - remain_length
            //获取接收数据长度,长度 = 设定长度 - 剩余长度
            this_time_rx_len = USART1_INFO_RX_BUF_NUM - hdma_usart1_rx.Instance->NDTR;

            //reset set_data_lenght
            //重新设定数据长度
            hdma_usart1_rx.Instance->NDTR = USART1_INFO_RX_BUF_NUM;

            //set memory buffer 
            //设定缓冲
            DMA2_Stream5->CR &= ~(DMA_SxCR_CT);
            
            //enable DMA
            //使能DMA
            __HAL_DMA_ENABLE(&hdma_usart1_rx);

            process_referee_imaTr_rx_buffer(nucinfo_rx_buf[1], this_time_rx_len);
        }
    }
}

const remote_control_t* get_usart_remote_control_p(void){
    return &remote_control;
}

const official_remote_control_t* get_official_remote_control_p(void)
{
    return &official_remote_control;
}

const custom_controller_arm_cmd_t* get_custom_controller_arm_cmd_p(void)
{
    return &custom_controller_arm_cmd;
}

// 帧新鲜度：timeout_ms 内是否收到过官方遥控器帧
uint8_t official_remote_is_fresh(uint32_t timeout_ms)
{
    if ((!official_remote_control.is_valid) || (official_remote_control.update_tick == 0)) {
        return 0;
    }

    return (HAL_GetTick() - official_remote_control.update_tick) <= timeout_ms;
}

// 帧新鲜度：timeout_ms 内是否收到过自定义控制器帧
uint8_t custom_controller_arm_cmd_is_fresh(uint32_t timeout_ms)
{
    if ((!custom_controller_arm_cmd.is_valid) || (custom_controller_arm_cmd.update_tick == 0)) {
        return 0;
    }

    return (HAL_GetTick() - custom_controller_arm_cmd.update_tick) <= timeout_ms;
}

// 内容新鲜度：timeout_ms 内控制内容（关节/夹爪/铰链）是否发生过变化
uint8_t custom_controller_arm_cmd_content_is_fresh(uint32_t timeout_ms)
{
    if (!custom_controller_arm_cmd_is_fresh(500) || (!custom_controller_arm_cmd.is_valid) || (custom_controller_arm_cmd.content_update_tick == 0)) {
        return 0;
    }

    return (HAL_GetTick() - custom_controller_arm_cmd.content_update_tick) <= timeout_ms;
}
