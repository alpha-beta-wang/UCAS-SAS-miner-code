#include "service_can.h"
#include "detect_task.h"

#ifdef MINER_ARM
#include "motor_damiao.h"
#include "motor_dji.h"
#include "serial_arm.h"

// 机械臂电机对象声明（在arm_task.cpp中定义）
extern DMMotor armMotor[8];
extern DJIMotor hingeMotor;
// NUC串口通信消息（在CAN_receive.c中定义）
extern SerialArm_down_t serialArmDownMessage1;
extern SerialArm_down_t serialArmDownMessage4;
#endif

void Can1RxCallback(CAN_RxBuffer *can_rx)
{
#ifdef MINER_ARM
    switch (can_rx->header.StdId) {
        // NUC串口通信 - 机械臂解算数据
        case CAN_ARM_SERIAL_RX_ID_1:
            SerialArm_down_decode(can_rx->data, &serialArmDownMessage1);
            detect_hook(ARM_SERIAL_TOE);
            break;
        case CAN_ARM_SERIAL_RX_ID_4:
            SerialArm_down_decode(can_rx->data, &serialArmDownMessage4);
            detect_hook(ARM_SERIAL_TOE);
            break;
        default:
            break;
    }
#else
    switch (can_rx->header.StdId) {
        default:
            break;
    }
#endif
}

void Can2RxCallback(CAN_RxBuffer *can_rx)
{
#ifdef MINER_ARM
    
    CanFrame frame;
    frame.id = can_rx->header.StdId;
    frame.len = can_rx->header.DLC;
    for (uint8_t i = 0; i < 8; i++)
        frame.data[i] = can_rx->data[i];
    
    switch (can_rx->header.StdId) {
        // DM机械臂电机 1-6号 (主ID)
        case CAN_ARM1_MST_ID:
            if (armMotor[1].update(frame))
                detect_hook(ARM_M1_TOE);
            break;

        case CAN_ARM2_MST_ID:
            if (armMotor[2].update(frame))
                detect_hook(ARM_M2_TOE);
            break;

        case CAN_ARM3_MST_ID:
            if (armMotor[3].update(frame))
                detect_hook(ARM_M3_TOE);
            break;

        case CAN_ARM4_MST_ID:
            if (armMotor[4].update(frame))
                detect_hook(ARM_M4_TOE);
            break;

        case CAN_ARM5_MST_ID:
            if (armMotor[5].update(frame))
                detect_hook(ARM_M5_TOE);
            break;

        case CAN_ARM6_MST_ID:
            if (armMotor[6].update(frame))
                detect_hook(ARM_M6_TOE);
            break;
            
        case CAN_ARM_GRIPPER_MST_ID:
            if (armMotor[7].update(frame)) {
                // 夹爪电机，暂时不添加detect_hook（如需要可在detect_task.h中添加ARM_M7_TOE定义）
            }
            break;
            
        // 机械臂铰链电机 (DJI M3508
        case CAN_ARM_LIFTING_ID:
            if (hingeMotor.update(frame))
                detect_hook(ARM_LIFTING_TOE);
            break;
            
        default:
            break;
    }
#else
    switch (can_rx->header.StdId) {
        default:
            break;
    }
#endif
}

void serviceCanInit(void)
{
    CAN_Init(&hcan1, Can1RxCallback);
    CAN_Init(&hcan2, Can2RxCallback);

    CAN_Filter_Mask_Config(&hcan1, CanFilter_0 | CanFifo_0 | Can_STDID | Can_DataType, 0x000, 0x000);  // 接收所有报文
    CAN_Filter_Mask_Config(&hcan2, CanFilter_1 | CanFifo_0 | Can_STDID | Can_DataType, 0x000, 0x000);  // 接收所有报文
}