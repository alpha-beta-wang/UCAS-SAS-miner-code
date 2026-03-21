#ifndef SERVICE_CAN_H
#define SERVICE_CAN_H

// C++头文件必须在 extern "C" 之前包含
#ifdef __cplusplus
#include "motor_def.h"     // 包含MotorType枚举和template函数
#include "motor_damiao.h"
#include "motor_dji.h"
#endif

// C兼容头文件
#include "drv_can.h"
#include "board_communication.h"
#include "detect_task.h"
// #include "serial_arm.h"

#ifdef __cplusplus
extern "C" {
#endif

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

// CAN消息ID枚举
typedef enum {

    // 双主板通信 — can1
    CAN_G_STM1_CAN_ID = 0x2FF,  // 双主板通信通道
    CAN_G_STM2_CAN_ID = 0x2FE,
    CAN_G_STM3_CAN_ID = 0x2FD,
    CAN_G_STM4_CAN_ID = 0x2FA,
    CAN_G_STM5_CAN_ID = 0x2FB,

    // CHASSIS — can1 
    CAN_CHASSIS_ALL_ID = 0x200,  // can1
    CAN_3508_M1_ID = 0x201, // 左前
    CAN_3508_M2_ID = 0x202, // 右前
    CAN_3508_M3_ID = 0x203, // 左后
    CAN_3508_M4_ID = 0x204, // 右后

    // ARM — 上c板 can2
    CAN_ARM1_SLV_ID = 0x01,
    CAN_ARM2_SLV_ID = 0x02,
    CAN_ARM3_SLV_ID = 0x03,
    CAN_ARM4_SLV_ID = 0x04,
    CAN_ARM5_SLV_ID = 0x05,
    CAN_ARM6_SLV_ID = 0x06,
    CAN_ARM_GRIPPER_SLV_ID = 0x07,

    CAN_ARM1_MST_ID = 0x101,  // DM10010
    CAN_ARM2_MST_ID = 0x102,  // DM8009
    CAN_ARM3_MST_ID = 0x103,  // 后四个均为DM4310
    CAN_ARM4_MST_ID = 0x104,
    CAN_ARM5_MST_ID = 0x105,
    CAN_ARM6_MST_ID = 0x106,
    CAN_ARM_GRIPPER_MST_ID = 0x107,

    CAN_ARM_LIFTING_ID = 0x201, // 机械臂铰链电机

    // NUC串口通讯 — can?
    CAN_ARM_SERIAL_RX_ID_1 = 0x005,
    CAN_ARM_SERIAL_RX_ID_4 = 0x006,
    CAN_ARM_SERIAL_TX_ID = 0x521,    // NUC串口通讯，用于机械臂解算数据的交互
    CAN_ARM_SERIAL_TX_ID_1 = 0x522,  // 电机1-3
    CAN_ARM_SERIAL_TX_ID_2 = 0x523,  // 电机4-6
    // TAU_G 通信
    CAN_ARM_TAUG_POS_ID = 0x210,     // 电控 -> 上位机: 关节角 (两帧, state=0/1)
    CAN_ARM_TAUG_TOR_ID = 0x301,     // 上位机 -> 电控: 力矩 (两帧, state=0/1)
                                     // MINER_GIMBAL_CHASSIS

    // IK 通信
    CAN_ARM_IK_Q_CMD_ID = 0x211,     // 上位机 -> 电控: 关节角指令 (两帧, state=0/1)
    CAN_ARM_IK_POSE_ID = 0x220,      // 电控 -> 上位机: 末端位姿 (一帧)
    
    // gimbal — 下c板 can2         
    CAN_CAMERA_LIFTING_ID = 0x202,
    CAN_CAMERA_ALL_ID = 0x1FF,
    CAN_CAMERA_PITCH_ID = 0x101,
    CAN_CAMERA_YAW_ID = 0x102,

} can_msg_id_e;

void serviceCanInit(void);

#ifdef __cplusplus
}
#endif

#endif  // SERVICE_CAN_H
