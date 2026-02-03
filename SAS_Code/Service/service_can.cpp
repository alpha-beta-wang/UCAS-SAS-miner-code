#include "service_can.h"

#ifdef MINER_ARM
// 机械臂电机对象声明（在arm_task.cpp中定义
extern DMMotor armMotor[8];
extern DJIMotor hingeMotor;
// NUC串口通信消息（在CAN_receive.c中定义
extern SerialArm_down_t serialArmDownMessage1;
extern SerialArm_down_t serialArmDownMessage4;
#endif

#ifdef MINER_GIMBAL_CHASSIS
// 云台电机对象声明（在gimbal_task.cpp中定义
extern DMMotor gimbalYawMotor;
extern DMMotor gimbalPitchMotor;
extern DJIMotor gimbalHingeMotor;

// 底盘电机对象声明（在chassis_task.cpp中定义
extern DJIMotor chassisMotorLF;
extern DJIMotor chassisMotorRF;
extern DJIMotor chassisMotorLB;
extern DJIMotor chassisMotorRB;

// 双板通讯链路
extern CanLink* init_gimbal_chassis_board_link(void);
static CanLink* gimbal_link = NULL;
#endif

void Can1RxCallback(CAN_RxBuffer *can_rx)
{
    CanFrame frame;
    frame.id = can_rx->header.StdId;
    frame.len = can_rx->header.DLC;
    for (uint8_t i = 0; i < 8; i++)
        frame.data[i] = can_rx->data[i];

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
#elif defined(MINER_GIMBAL_CHASSIS)
    switch (can_rx->header.StdId) {
        // 双板通讯数据接收
        case CAN_G_STM1_CAN_ID:
        case CAN_G_STM2_CAN_ID:
        case CAN_G_STM3_CAN_ID:
        {
            // 获取双板通讯链路（懒加载
            if (gimbal_link == NULL) {
                gimbal_link = init_gimbal_chassis_board_link();
            }
            
            // 调用接收回调处理
            if (gimbal_link != NULL) {
                gimbal_link->onRx(&frame);
                detect_hook(GIMBALSTM32_TOE);
            }
            break;
        }
        
        // 底盘电机反馈数据 (CAN1: 0x201-0x204)
        case CAN_3508_M1_ID:  // 左前
            if (chassisMotorLF.update(frame))
                detect_hook(CHASSIS_LF_M_TOE);
            break;
        
        case CAN_3508_M2_ID:  // 右前
            if (chassisMotorRF.update(frame))
                detect_hook(CHASSIS_RF_M_TOE);
            break;
        
        case CAN_3508_M3_ID:  // 左后
            if (chassisMotorLB.update(frame))
                detect_hook(CHASSIS_LB_M_TOE);
            break;
        
        case CAN_3508_M4_ID:  // 右后
            if (chassisMotorRB.update(frame))
                detect_hook(CHASSIS_RB_M_TOE);
            break;
            
        default:
            break;
    }
#endif
}

void Can2RxCallback(CAN_RxBuffer *can_rx)
{
    CanFrame frame;
    frame.id = can_rx->header.StdId;
    frame.len = can_rx->header.DLC;
    for (uint8_t i = 0; i < 8; i++)
        frame.data[i] = can_rx->data[i];

#ifdef MINER_ARM  
    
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
#elif defined(MINER_GIMBAL_CHASSIS)

    switch (can_rx->header.StdId) {
        // 云台YAW轴电机 (DM4310
        case CAN_CAMERA_YAW_ID:
            if (gimbalYawMotor.update(frame))
                detect_hook(GIMBALS_CAMERA_YAW_TOE);
            break;
        
        // 云台PITCH轴电机 (DM4310
        case CAN_CAMERA_PITCH_ID:
            if (gimbalPitchMotor.update(frame))
                detect_hook(GIMBALS_CAMERA_PITCH_TOE);
            break;
        
        // 云台铰链电机 (DJI M3508
        case CAN_CAMERA_LIFTING_ID:
            if (gimbalHingeMotor.update(frame))
                detect_hook(GIMBALS_CAMERA_LIFTING_TOE);
            break;
            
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