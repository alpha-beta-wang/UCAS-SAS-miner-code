#include "service_can.h"

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

void Can1RxCallback(CAN_RxBuffer *can_rx)
{
    switch (can_rx->header.StdId) {
        default:
            break;
    }
}

void Can2RxCallback(CAN_RxBuffer *can_rx)
{
    switch (can_rx->header.StdId) {
            speed_ctrl.update();
        default:
            break;
    }
}

void serviceCanInit(void)
{
    CAN_Init(&hcan1, Can1RxCallback);
    CAN_Init(&hcan2, Can2RxCallback);

    CAN_Filter_Mask_Config(&hcan1, CanFilter_0 | CanFifo_0 | Can_STDID | Can_DataType, 0x000, 0x000);  // 接收所有报文
    CAN_Filter_Mask_Config(&hcan2, CanFilter_1 | CanFifo_0 | Can_STDID | Can_DataType, 0x000, 0x000);  // 接收所有报文
}