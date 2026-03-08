#include "main.h"
#include "NUC_communicate.h"
#include "robot_total_mode_task.h"
#include "struct_typedef.h"
#include "detect_task.h"
#include "OLED.h"
#include "cmsis_os.h"
#include "string.h"
#include "bsp_usart.h"
#include "referee.h"   
#include "protocol.h"
#include "CRC8_CRC16.h"
#include "robot_config.h"

//***************任务相关宏定义***************************//
#define ROBOT_NUC_TASK_INIT_TIME 1000  // 1000ms初始化
#define ROBOT_NUC_TASK_TIME 100  // 100ms执行一次

//***************全局变量*******************************//
extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart1_rx;
static uint8_t nucinfo_rx_buf[2][NUCINFO_RX_BUF_NUM]; //防止DMA传输越界
static remote_control_t remote_control; //裁判系统图传链路
static custom_robot_data_t custom_robot_p;
static custom_controller_arm_cmd_t custom_controller_arm_cmd;
#ifdef USE_USART
static uint8_t gimbalreadmark = NUC_DATA_NOT_AVAILABLE;  //数据使用标志，值为0表明数据不可用（已使用过），值为1表明数据可用（被接收后尚未被使用）
static uint8_t shootreadmark = NUC_DATA_NOT_AVAILABLE;
static fromNUC_t nuc_ctrl; 
static toNUC_t toNUCData; 

#endif

void NUC_com_init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num)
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
void nuc_control_init(void)
{
    NUC_com_init(nucinfo_rx_buf[0], nucinfo_rx_buf[1], NUCINFO_RX_BUF_NUM);
}

//图传链路串口中断

/// @brief 用于从大端字节序的 payload 中解析出一个 uint16_t 数值
static uint16_t unpack_u16_be(const uint8_t *data)
{
    return ((uint16_t)data[0] << 8) | data[1];
}

/// @brief 解析自定义控制器命令 
static void update_custom_controller_arm_cmd(void)
{
    uint8_t i = 0;

    for (i = 0; i < CUSTOM_CONTROLLER_ARM_JOINT_COUNT; i++) {
        custom_controller_arm_cmd.joint_raw[i] = unpack_u16_be(&custom_robot_p.data[i * 2]);
    }

    custom_controller_arm_cmd.gripper_signal = custom_robot_p.data[12];
    custom_controller_arm_cmd.hinge_signal = custom_robot_p.data[13];
    custom_controller_arm_cmd.update_tick = HAL_GetTick();
    custom_controller_arm_cmd.is_valid = 1;
}

/// @brief 根据 cmd_id 分发处理裁判系统图传链路单帧 payload
/// @param cmd_id     协议命令 ID
/// @param payload    payload 数据指针（已通过 CRC 校验
/// @param payload_len payload 字节长度
static void process_referee_imaTr_cmd(uint16_t cmd_id, const uint8_t *payload, uint16_t payload_len)
{
    switch (cmd_id) {
        case GRAPHIC_LINK_REMOTE_CONTROL_DATA_CMD_ID:
        {
            if (payload_len < sizeof(remote_control_t)) {
                return;
            }

            memcpy(&remote_control, payload, sizeof(remote_control_t));
            detect_hook(REFEREE_CONTROL_TOE);
#ifdef LED_USART
            aRGB_led_show(0xFF00FF00);
#endif
        }
        break;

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
    while ((offset + REF_PROTOCOL_HEADER_SIZE + REF_PROTOCOL_CMD_SIZE + REF_PROTOCOL_CRC16_SIZE) <= rx_len) {
        frame_header_struct_t header;
        uint16_t cmd_id = 0;
        uint16_t frame_len = 0;
        uint16_t payload_len = 0;
        uint16_t index = 0;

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
            this_time_rx_len = NUCINFO_RX_BUF_NUM- hdma_usart1_rx.Instance->NDTR;

            //reset set_data_lenght
            //重新设定数据长度
            hdma_usart1_rx.Instance->NDTR = NUCINFO_RX_BUF_NUM;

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
            this_time_rx_len = NUCINFO_RX_BUF_NUM - hdma_usart1_rx.Instance->NDTR;

            //reset set_data_lenght
            //重新设定数据长度
            hdma_usart1_rx.Instance->NDTR = NUCINFO_RX_BUF_NUM;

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

#ifdef USE_USART
// 提供实时更新的NUC命令对应的数据指针
const fromNUC_t *get_nuc_control_point(void)
{
    return (const fromNUC_t*)&nuc_ctrl;
}


//数据解析
static void sbus_to_nucCtrl(volatile const uint8_t *sbus_buf, fromNUC_t *nuc_ctrl)
{
    if (sbus_buf == NULL || nuc_ctrl == NULL)
    {
        return;
    }
    (*nuc_ctrl)=(*((fromNUC_t*)sbus_buf));
}

//标记数据的接收状态
//云台
void gimbal_set_read_mark(void)
{
    gimbalreadmark = NUC_DATA_AVAILABLE;   //数据刚刚被接收，尚未使用
}

void gimbal_clear_read_mark(void)
{
    gimbalreadmark = NUC_DATA_NOT_AVAILABLE;
}

int gimbal_NUC_is_available(void)
{
    return (gimbalreadmark == NUC_DATA_AVAILABLE);
}
//发射
void shoot_set_read_mark(void)
{
    shootreadmark = NUC_DATA_AVAILABLE;   //数据刚刚被接收，尚未使用
}

void shoot_clear_read_mark(void)
{
    shootreadmark = NUC_DATA_NOT_AVAILABLE;
}

int shoot_NUC_is_available(void)
{
    return (shootreadmark == NUC_DATA_AVAILABLE);
}

// 检验NUC数据是否出错，
static int8_t verifiy_pass(void)
{
    uint8_t i;
    uint8_t sum = 0;
    uint8_t * data = (uint8_t *) &nuc_ctrl;
    for(i=1;i<sizeof(fromNUC_t)-2;i++)
        sum += data[i];
    if(nuc_ctrl.checksum == sum)
        return 1;
    else
        return 0;
}

void send_to_nuc(toNUC_t * data)
{
    static uint8_t usart_tx_buf[sizeof(toNUC_t)];
    memcpy(usart_tx_buf, (uint8_t*)data, sizeof(toNUC_t));
    usart1_tx_dma_enable(usart_tx_buf, sizeof(toNUC_t));
}


void to_nuc_send_task(void const *pvParameters)
{
    osDelay(ROBOT_NUC_TASK_INIT_TIME);
    #ifdef USE_CUSTOM_UI
    graphic_init();
    #endif
    while(1)
    {
        #ifdef TEST_USART
        send_to_nuc(&nuc_ctrl);
        #else
        // get_toNUCData(&toNUCData);
        // send_to_nuc(&toNUCData);
        #endif
        #ifdef USE_CUSTOM_UI
        graphic_data_update();
        #endif
        osDelay(ROBOT_NUC_TASK_TIME);
    }
}

int found_armor(void)
{
    if(toe_is_error(MINI_PC_TOE))
        return 0;
    if(nuc_ctrl.shoot == 1)
        return 1;
    else
        return 0;
}

int found_armorUp(void)
{
    if(toe_is_error(MINI_PC_TOE))
        return 0;
    if(nuc_ctrl.shootUp == 1)
        return 1;
    else
        return 0;
}

#endif

const remote_control_t* get_usart_remote_control_p(void){
    return &remote_control;
}

const custom_controller_arm_cmd_t* get_custom_controller_arm_cmd_p(void)
{
    return &custom_controller_arm_cmd;
}

uint8_t custom_controller_arm_cmd_is_fresh(uint32_t timeout_ms)
{
    if ((!custom_controller_arm_cmd.is_valid) || (custom_controller_arm_cmd.update_tick == 0)) {
        return 0;
    }

    return (HAL_GetTick() - custom_controller_arm_cmd.update_tick) <= timeout_ms;
}

const custom_robot_data_t* get_custom_robot_P(void){
    return &custom_robot_p;
}
