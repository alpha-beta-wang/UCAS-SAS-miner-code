#include "service_can.h"
#include "tau_g.h"

#ifdef MINER_ARM
// 机械臂电机对象声明（在arm_task.cpp中定义
extern DMMotor armMotor[8];
extern DJIMotor hingeMotor;
// NUC串口通信消息
// extern SerialArm_down_t serialArmDownMessage1;
// extern SerialArm_down_t serialArmDownMessage4;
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

void Can1RxCallback(CanFrame *frame)
{
#ifdef MINER_ARM

    // NUC -> 电控：tau_g 力矩（两帧）
    tau_g_on_rx_frame(frame->data);
    detect_hook(ARM_SERIAL_TOE);

#elif defined(MINER_GIMBAL_CHASSIS)

    // 获取双板通讯链路（懒加载
    if (gimbal_link == NULL)
        gimbal_link = init_gimbal_chassis_board_link();              
    // 调用接收回调处理
    if (gimbal_link != NULL) {
        gimbal_link->onRx(frame);
        detect_hook(GIMBALSTM32_TOE);
    }

    // 底盘电机反馈数据 (CAN1: 0x201-0x204)
    if (chassisMotorLF.update(*frame))
        detect_hook(CHASSIS_LF_M_TOE);
    if (chassisMotorRF.update(*frame))
        detect_hook(CHASSIS_RF_M_TOE);
    if (chassisMotorLB.update(*frame))
        detect_hook(CHASSIS_LB_M_TOE);
    if (chassisMotorRB.update(*frame))
        detect_hook(CHASSIS_RB_M_TOE);

#endif
}

void Can2RxCallback(CanFrame *frame)
{
#ifdef MINER_ARM  

    if (armMotor[1].update(*frame))
        detect_hook(ARM_M1_TOE);
    if (armMotor[2].update(*frame))
        detect_hook(ARM_M2_TOE);
    if (armMotor[3].update(*frame))
        detect_hook(ARM_M3_TOE);    
    if (armMotor[4].update(*frame))
        detect_hook(ARM_M4_TOE);
    if (armMotor[5].update(*frame))
        detect_hook(ARM_M5_TOE);
    if (armMotor[6].update(*frame))
        detect_hook(ARM_M6_TOE);
    if (armMotor[7].update(*frame)) {
        // 夹爪电机，暂时不添加detect_hook（如需要可在detect_task.h中添加ARM_M7_TOE定义）
    }
    if (hingeMotor.update(*frame))
        detect_hook(ARM_LIFTING_TOE);
    
#elif defined(MINER_GIMBAL_CHASSIS)

    // 云台YAW轴电机 (DM4310
    if (gimbalYawMotor.update(*frame))
        detect_hook(GIMBALS_CAMERA_YAW_TOE);
    // 云台PITCH轴电机 (DM4310
    if (gimbalPitchMotor.update(*frame))
        detect_hook(GIMBALS_CAMERA_PITCH_TOE);
    // 云台铰链电机 (DJI M3508
    if (gimbalHingeMotor.update(*frame))
        detect_hook(GIMBALS_CAMERA_LIFTING_TOE);
   
#endif
}

void serviceCanInit(void)
{
    CAN_Init(&hcan1, Can1RxCallback);
    CAN_Init(&hcan2, Can2RxCallback);

    CAN_Filter_Mask_Config(&hcan1, CanFilter_0 | CanFifo_0 | Can_STDID | Can_DataType, 0x000, 0x000);  // 接收所有报文
    CAN_Filter_Mask_Config(&hcan2, CanFilter_1 | CanFifo_0 | Can_STDID | Can_DataType, 0x000, 0x000);  // 接收所有报文
}
