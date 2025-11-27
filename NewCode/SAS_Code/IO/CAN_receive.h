/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       can_receive.c/h
  * @brief      there is CAN interrupt function  to receive motor data,
  *             and CAN send function to send motor current to control motor.
  *             这里是CAN中断接收函数，接收电机数据,CAN发送函数发送电机电流控制电机.
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *  V1.1.0     Nov-11-2019     RM              1. support hal lib
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

  #ifndef CAN_RECEIVE_H
  #define CAN_RECEIVE_H
  
  #include "struct_typedef.h"
  #include "robot_config.h"
  #include "debug_config.h"
  #include "serial_arm.h"
  #include "cmsis_os.h"
  #include "OLED.h"
  #include "bsp_rng.h"
  #include "main.h"
  #include "detect_task.h"
  #include "SerialEncoderCP.h"

  //rm motor data
  typedef struct
  {
      uint16_t ecd;
      int16_t speed_rpm;//revolutions per minute每分钟转速
      int16_t given_current;
      uint8_t temperate;//温度
  } motor_measure_t;
  
  #ifdef MINER
  
  typedef struct  //DM型号电机返回数据接收
  {
      uint8_t id;
      uint8_t state;
      uint16_t p_int;
      uint16_t v_int;
      uint16_t t_int;
      fp32 pos;
      fp32 vel;
      fp32 tor;
      fp32 Tmos;//驱动器上MOS平均温度
      fp32 Tcoil;//电机内部线圈平均温度
  } DM_motor_para;
  
  typedef struct
  {
      fp32 PMAX;
      fp32 VMAX;
      fp32 TMAX;
  } DM_motor_tmp;
  
  
  
  typedef struct
  {
      DM_motor_para para;
      DM_motor_tmp tmp;
  
  } DM_motor_measure_t;
  
  #endif
  
  
  #ifdef SENTRY
  // #define CHASSIS_GIMBAL_CAN hcan1
  // #define CHASSIS_CAN hcan2
  // #define GIMBAL_CAN hcan2
  #define CHASSIS_CAN hcan1
  #define GIMBAL_CAN hcan2
  #define SHOOT_CAN hcan2
  
  //上云台发送的数据结构体
  // typedef struct
  // {
  //     int8_t x;		//[-127,127]线性映射
  //     int8_t y;		//
  //     int8_t w;		//
  //     int8_t nextmode; //下一个模式
  //     int16_t yawAngle;//C
  // }betweenTwoSTM_t;
  
  #ifdef SENTRY_GIMBAL
  typedef struct 
  {
      uint16_t heatLimte;
      uint16_t heat;
  }power_and_heat_t;
  
  #endif
  
  typedef enum
  {
      CAN_FROM_NUC=0x005, //can1 NUC数据
      CAN_HEAT_AND_POWER=0x001,
  
      CAN_CHASSIS_ALL_ID = 0x200, //can1
      CAN_3508_M1_ID = 0x201,
      CAN_3508_M2_ID = 0x202,
      CAN_3508_M3_ID = 0x203,
      CAN_3508_M4_ID = 0x204,
  
      CAN_YAW_CAN1_ID = 0x1FF, //can1
      CAN_YAW_MOTOR_ID = 0x205,
  
      CAN_GIMBAL_ALL_ID = 0x1FF, //can2
      CAN_PIT_MOTOR_ID = 0x206,
      CAN_TRIGGER_MOTOR_ID = 0x207,
  
      CAN_SHOOT_ALL_ID=0X200, //can2
      CAN_SHOOT_3508_ID_1=0X201,
      CAN_SHOOT_3508_ID_2=0X202,
      CAN_SHIFT_2006_ID=0x203,
  
  } can_msg_id_e;
  
  typedef enum
  {
      CHASSIS_LF_M,         //M3508
      CHASSIS_RF_M,
      CHASSIS_RB_M,
      CHASSIS_LB_M,
      YAW_GM,
      PITCH_GM,
      SHOOT_TRIGGER, 
      SHOOT_FRIC_L,
      SHOOT_FRIC_R,
      SHOOT_SHIFT,
      LENGTH_OF_MOTOR_ID,
      
  } motor_virtual_ID;
  
  // void CAN_cmd_chassis_M3508(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);
  // void CAN_cmd_chassis_GM6020(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);
  extern void CAN_cmd_gimbal(int16_t pitch, int16_t shoot);
  extern void CAN_cmd_yaw(int16_t yaw);
  extern void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);
  extern void CAN_cmd_shoot(int16_t motor5, int16_t motor6);
  // extern betweenTwoSTM_t *get_between_two_STM_message_point(void);
  
  #elif defined(MINER)
  #define DM_MOTOR_NUM 8//工程机器人所用的DM系列电机数量
  
  #define BETWEEN_TWO_STM_CAN hcan1//双主板通信通道
  #define CHASSIS_CAN hcan1
  #define ARM_SERIAL_CAN hcan1 //NUC串口通讯，用于机械臂解算数据的交互
  #define GIMBAL_CAMERA_CAN hcan2
  #define GIMBAL_ARM_CAN hcan2
  #define ARM_LIFTING_CAN hcan2  //机械臂铰链
  
  /* CAN send and receive ID */
  
  //双主板通信
  typedef struct
  {
      //    int8_t x;		//[-127,127]线性映射  底盘前后运动
      //    int8_t y;		//
      //    int8_t w;		//
      //    int16_t yawAngle;//C
      //    int8_t camera_lifting; //相机抬升
      //    int8_t camera_pitch;
      //    int8_t camera_yaw;
      //    int8_t nextmode; //下一个模式
      uint8_t robotMode;
      uint8_t switch_A;
      uint8_t switch_B;
      int16_t rc_ch[4];
      int16_t keyboard_value;
      uint8_t chassisOrArm;//用于键鼠信号的底盘与机械臂隔离
      uint8_t whetherKeyChange;//双板通讯的键鼠信号是否改变
      int16_t mouseX;
      int16_t mouseY;
  }betweenTwoSTM_t;
  
  typedef enum
  {
      CAN_FROM_NUC=0x005,
      CAN_G_STM1_CAN_ID=0x2FF, //双主板通信通道
      CAN_G_STM2_CAN_ID=0x2FE,
      CAN_G_STM3_CAN_ID=0x2FD,

// MINER_GIMBAL_CHASSIS  
      CAN_CHASSIS_ALL_ID = 0x200,//can1
      CAN_3508_M1_ID = 0x201,
      CAN_3508_M2_ID = 0x202,
      CAN_3508_M3_ID = 0x203,
      CAN_3508_M4_ID = 0x204,
      
// MINER_ARM
      // 达妙电机master ID，电机发送id为1-6，模式改为在开始时写入
      //CAN_ARM_ALL_ID = 0x201,//can2
      CAN_ARM_M1_MST_ID = 0x101, //DM10010
      CAN_ARM_M2_MST_ID = 0x102, //DM8009
      CAN_ARM_M3_MST_ID = 0x103, //后四个均为DM4310
      CAN_ARM_M4_MST_ID = 0x104,
      CAN_ARM_M5_MST_ID = 0x105,
      CAN_ARM_M6_MST_ID = 0x106,

      CAN_LIFTING_ALL_ID = 0x200,
      CAN_ARM_LIFTING_ID = 0x201,
      
      CAN_ARM_SERIAL_RX_ID_1 = 0x005,
      CAN_ARM_SERIAL_RX_ID_4 = 0x006,
      CAN_ARM_SERIAL_TX_ID = 0x521,//NUC串口通讯，用于机械臂解算数据的交互
      CAN_ARM_SERIAL_TX_ID_1 = 0x522,  // 电机1-3
      CAN_ARM_SERIAL_TX_ID_2 = 0x523,  // 电机4-6
// MINER_GIMBAL_CHASSIS
      CAN_CAMERA_LIFTING_ID = 0x202,
      CAN_CAMERA_ALL_ID = 0x1FF,
      CAN_CAMERA_PITCH_ID = 0x101,
      CAN_CAMERA_YAW_ID = 0x102,
  
  } can_msg_id_e;
  
  typedef enum
  {
      CHASSIS_LF_M,         //M3508
      CHASSIS_RF_M,
      CHASSIS_RB_M,
      CHASSIS_LB_M,
      GIMBAL_ARM_LIFTING_M,
      GIMBAL_CAMERA_LIFTING_M,
      LENGTH_OF_MOTOR_ID, //GM系列电机数量
      GIMBAL_ARM_M1,
      GIMBAL_ARM_M2,
      GIMBAL_ARM_M3,
      GIMBAL_ARM_M4,
      GIMBAL_ARM_M5,
      GIMBAL_ARM_M6,
      GIMBAL_CAMERA_PITCH_M,
      GIMBAL_CAMERA_YAW_M,//DM系列电机       
      
  } motor_virtual_ID;
  
  extern void CAN_cmd_gimbal(int16_t pitch, int16_t shoot);
  extern void CAN_cmd_yaw(int16_t yaw);
  extern void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);
  extern void CAN_cmd_shoot(int16_t motor5, int16_t motor6);
  extern void DM_GET_MOTOR_MEASURE(DM_motor_measure_t* ptr, uint8_t* data);
  extern betweenTwoSTM_t *get_between_two_STM_message_point(void);
  extern uint8_t CAN_cmd_arm_motor_enable(uint16_t motor_id, uint16_t ctrl_mode);
  extern void CAN_cmd_camare_motor_enable(uint16_t motor_id);
  extern void CAN_cmd_arm_motor_write_reg(uint16_t motor_id, uint8_t rid, uint8_t d0, uint8_t d1, uint8_t d2, uint8_t d3);
  extern void CAN_cmd_arm_motor_vel(uint16_t motor_id, fp32 pos, fp32 vel);
  extern uint8_t CAN_cmd_arm_motor_MIT(uint16_t motor_id, DM_motor_tmp tmp, fp32 pos, fp32 vel, fp32 kp, fp32 kd, fp32 tor);     
  extern void CAN_cmd_arm_motor_clear_err(uint16_t motor_id, uint16_t mode_id);
  extern void CAN_cmd_arm_lifting(int16_t motor1);
  extern void CAN_cmd_betweentwoSTM1(uint8_t robotMode, uint8_t switch_A, uint8_t switch_B, int16_t keyboard_value, uint8_t chassisOrArm, uint8_t whetherKeyChange);
  extern void CAN_cmd_betweentwoSTM2(int16_t rc_ch1, int16_t rc_ch2, int16_t rc_ch3, int16_t rc_ch4);
  extern void CAN_cmd_betweentwoSTM3(int16_t mouseX, int16_t mouseY);
  extern void CAN_cmd_serialArmUp(SerialArm_up_formated_t* serialArmUpFormatedMessage);
  extern void CAN_cmd_serialArmUp_1(SerialArm_down_formated_t* serialArmUpFormatedMessage);
  extern void CAN_cmd_serialArmUp_2(SerialArm_down_formated_t* serialArmUpFormatedMessage);
  extern void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);
  extern void CAN_cmd_camera_pitch(uint16_t motor_id, fp32 pos, fp32 vel);
  extern void CAN_cmd_camera_yaw(uint16_t motor_id, fp32 pos, fp32 vel);
  extern void CAN_cmd_camera_lifting(int16_t motor2);
  extern const DM_motor_measure_t *get_DM_motor_measure_point(uint8_t i);
  extern const SerialArm_down_t* get_arm_serial_down_message_point_1(void);
  extern const SerialArm_down_t* get_arm_serial_down_message_point_4(void);
  extern int32_t float_to_uint(fp32 x_float, fp32 x_min, fp32 x_max, int32_t bits);
  extern fp32 uint_to_float(int32_t x_int, fp32 x_min, fp32 x_max, int32_t bits);
  
  #else
  #define CHASSIS_CAN hcan1
  #define GIMBAL_CAN hcan2
  #define SHOOT_CAN hcan2
  /* CAN send and receive ID */
  #ifdef HERO
  typedef enum
  {
      CAN_FROM_NUC=0x005, //can1 NUC数据
  
      CAN_CHASSIS_ALL_ID = 0x200, //can1
      CAN_SHOOT_TRIGGER_ID = 0x1FF, //can1
      CAN_3508_M1_ID = 0x201,
      CAN_3508_M2_ID = 0x202,
      CAN_3508_M3_ID = 0x203,
      CAN_3508_M4_ID = 0x204,
      CAN_TRIGGER_MOTOR_ID = 0x207,
  
      CAN_YAW_CAN1_ID = 0x1FF, //can1
      CAN_YAW_MOTOR_ID = 0x205,
  
      CAN_GIMBAL_ALL_ID = 0x1FF, //can2
      CAN_PIT_MOTOR_ID = 0x206,
  
      CAN_SHOOT_ALL_ID=0X200, //can2
      CAN_SHOOT_3508_ID_1=0X201,
      CAN_SHOOT_3508_ID_2=0X202,
  
  } can_msg_id_e;
  #endif

  #ifdef INFANTRY
  typedef enum
  {
      CAN_FROM_NUC=0x005, //can1 NUC数据
  
      CAN_CHASSIS_ALL_ID = 0x200, //can1
      CAN_3508_M1_ID = 0x201,
      CAN_3508_M2_ID = 0x202,
      CAN_3508_M3_ID = 0x203,
      CAN_3508_M4_ID = 0x204,
  
      CAN_YAW_CAN1_ID = 0x1FF, //can1
      CAN_YAW_MOTOR_ID = 0x205,
  
      CAN_GIMBAL_ALL_ID = 0x1FF, //can2
      CAN_PIT_MOTOR_ID = 0x206,
      CAN_TRIGGER_MOTOR_ID = 0x207,
  
      CAN_SHOOT_ALL_ID=0X200, //can2
      CAN_SHOOT_3508_ID_1=0X201,
      CAN_SHOOT_3508_ID_2=0X202,
  
  } can_msg_id_e;
  #endif
  
  typedef enum
  {
      CHASSIS_LF_M,         //M3508
      CHASSIS_RF_M,
      CHASSIS_RB_M,
      CHASSIS_LB_M,
      YAW_GM,
      PITCH_GM,
      SHOOT_TRIGGER, 
      SHOOT_FRIC_L,
      SHOOT_FRIC_R,       
      LENGTH_OF_MOTOR_ID,
      
  } motor_virtual_ID;
  
  #ifndef HERO
  extern void CAN_cmd_gimbal(int16_t pitch, int16_t shoot);
  extern void CAN_cmd_yaw(int16_t yaw);
  extern void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);
  extern void CAN_cmd_shoot(int16_t motor5, int16_t motor6);
  #else
  extern void CAN_cmd_gimbal(int16_t pitch);
  extern void CAN_cmd_yaw(int16_t yaw);
  extern void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);
  extern void CAN_cmd_shoot(int16_t motor5, int16_t motor6,int16_t shoot);
  #endif
  #endif
  const motor_measure_t *get_motor_measure_point(uint8_t i);
  
  #ifdef USE_CAN
  #define NUC_DATA_AVAILABLE 1
  #define NUC_DATA_NOT_AVAILABLE 0
  
  
  typedef struct {
      int8_t vx;
      int8_t vy;
      int8_t w;
      int8_t delta_pitch;
      int16_t shoot:1;
      int16_t found:1;
      int16_t delta_yaw:14;
  } fromNUC_t;
  
  typedef struct
  {
      uint32_t start;                 // 开始符号，'S'
      uint32_t blood : 12;            // 剩余血量，不会高于4096
      uint32_t bullet_remaining : 12; // 剩余子弹，不会高于4096
      uint32_t my_color : 8;          // 本方颜色，32bit对齐
      uint32_t checksum;              // 校验和，前方所有数据按32bit分段直接相加
      uint32_t end;                   // 结束符号，'E'
  }toNUC_t;
  
  enum myColor_e {
      COLOR_RED = 0,
      COLOR_BLUE = 1,
  };
  
  const NUC_can_cmd_decoded_t *get_nuc_control_point(void);
  int found_armor(void);
  int found_armorUp(void);
  void gimbal_clear_read_mark(void);
  void gimbal_set_read_mark(void);
  int gimbal_NUC_is_available(void);
  int shoot_NUC_is_available(void);
  void shoot_clear_read_mark(void);
  void shoot_set_read_mark(void);
  void to_nuc_send_task(void const *pvParameters);
  #endif
  #ifdef OLED_CAN_RECEIVE
  void oled_can_receive(void);
  #endif
  #endif
  