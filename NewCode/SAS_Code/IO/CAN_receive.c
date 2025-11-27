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
  #include "CAN_receive.h"
  
  extern CAN_HandleTypeDef hcan1;
  extern CAN_HandleTypeDef hcan2;

  int test_miner_nuc=0;

  // motor data read
  #define GET_MOTOR_MEASURE(ptr, data)                                    \
      {                                                                   \
          (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);            \
          (ptr)->speed_rpm = (uint16_t)((data)[2] << 8 | (data)[3]);      \
          (ptr)->given_current = (uint16_t)((data)[4] << 8 | (data)[5]);  \
          (ptr)->temperate = (data)[6];                                   \
      }
  
  #ifdef MINER
  void DM_GET_MOTOR_MEASURE(DM_motor_measure_t* ptr, uint8_t* data)                                   
      {                                                                      
          (ptr)->para.id = (data[0])&0x0F;                                        
          (ptr)->para.state = (data[0])>>4;                                        
          (ptr)->para.p_int=(data[1]<<8)|data[2];                                  
          (ptr)->para.v_int=(data[3]<<4)|(data[4]>>4);                              
          (ptr)->para.t_int=((data[4]&0xF)<<8)|data[5];                              
          (ptr)->para.pos = uint_to_float(ptr->para.p_int, -12.5, 12.5, 16); /* (-12.5,12.5)  */       
          (ptr)->para.vel = uint_to_float(ptr->para.v_int, -30.0, 30.0, 12); /* (-45.0,45.0) */        
          (ptr)->para.tor = uint_to_float(ptr->para.t_int, -10.0, 10.0, 12); /* (-18.0,18.0) */          
          (ptr)->para.Tmos = (fp32)(data[6]);                                                                                                                                                                 
          (ptr)->para.Tcoil = (fp32)(data[7]);                                                                                                                                                                 
      }                                                                      
  
  #endif
  
  #define GET_NUC_MEASURE(ptr,data)                                       \
      {                                             \
          decode_serial(data, ptr);    \
          gimbal_set_read_mark();                   \
          shoot_set_read_mark();                    \
          detect_hook(MINI_PC_TOE);                 \
      }                                       
  static motor_measure_t motor_robot[LENGTH_OF_MOTOR_ID];
  #ifdef MINER
  int test_miner_enable=0;
  static DM_motor_measure_t DM_motor_robot[DM_MOTOR_NUM];
  
  #endif
  static CAN_TxHeaderTypeDef can_tx_message;
  static uint8_t can_send_data[8];
  #ifdef MINER
  betweenTwoSTM_t betweenTwoSTMMessage;
  SerialArm_down_t serialArmDownMessage1;
  SerialArm_down_t serialArmDownMessage4;
  #endif
  #ifdef USE_CAN
  static fromNUC_t nuc_ctrl_raw;
  static NUC_can_cmd_decoded_t nuc_ctrl;
  static uint8_t gimbalreadmark = NUC_DATA_NOT_AVAILABLE;  //数据使用标志，值为0表明数据不可用（已使用过），值为1表明数据可用（被接收后尚未被使用）
  static uint8_t shootreadmark = NUC_DATA_NOT_AVAILABLE;
  #endif
  
  #ifdef STM_STUDIO_CAN_SEND
  #ifdef SENTRY
  int16_t shootDownFricLSend;
  int16_t shootDownFricRSend;
  int16_t shootDownTriggerSend;
  #endif
  
  #endif
  
  #ifdef CAN_RECEIVE
  #ifdef HERO
  int16_t yawMotorReceive;
  int16_t pitchMotorReceive;
  int16_t shootMotorReceive;
  int16_t triggerMotorReceive;
  #endif
  #ifdef SENTRY_GIMBAL
  int16_t shootDownFricLReceive;
  int16_t shootDownFricRReceive;
  int16_t shootDownTriggerReceive;
  #endif
  #endif
  
  #ifdef SENTRY_GIMBAL
  static power_and_heat_t powerAndHeat;
  #endif
  /**
   * @brief          hal库CAN回调函数,接收电机数据
   * @param[in]      hcan:CAN句柄指针
   * @retval         none
   */
  void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan) {
      CAN_RxHeaderTypeDef rx_header;
      uint8_t rx_data[8];
  
      HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);
#ifdef SENTRY
      #ifndef CAN_RECEIVE
      switch (rx_header.StdId) {
          case CAN_3508_M1_ID:
          case CAN_3508_M2_ID:
          case CAN_3508_M3_ID:
          case CAN_3508_M4_ID:
          case CAN_YAW_MOTOR_ID:
          case CAN_PIT_MOTOR_ID:
          case CAN_TRIGGER_MOTOR_ID: {
              static uint8_t i = 0;
              // get motor id
              // 根据我们实际使用的修改
              i = rx_header.StdId - CAN_3508_M1_ID;
              if ((hcan == &SHOOT_CAN) && (i == 0 || i == 1 || i == 2)) {
                  GET_MOTOR_MEASURE(&motor_robot[i+SHOOT_FRIC_L], rx_data);
                  detect_hook(SHOOT_FRIC_L_TOE + i);
                  break;
              }
  
              GET_MOTOR_MEASURE(&motor_robot[i], rx_data);
              detect_hook(CHASSIS_LF_M_TOE + i);
              break;
          }
  
          case CAN_FROM_NUC:{
            test_miner_nuc++;
              GET_NUC_MEASURE(&nuc_ctrl,rx_data);
          }
  
          default: {
              break;
          }
      }
      #else
      if(hcan == &SHOOT_CAN){
          switch (rx_header.StdId){
              case CAN_GIMBAL_ALL_ID:
              pitchMotorReceive=(int16_t)(rx_data[2]<<8|rx_data[3]);
              triggerMotorReceive=(int16_t)(rx_data[4]<<8|rx_data[5]);
              break;
              case CAN_SHOOT_ALL_ID:
              shootMotorReceive=(int16_t)(rx_data[0]<<8|rx_data[1]);
              break;
              default: {
                  break;
              }
          }
      }else{
          switch (rx_header.StdId){
              case CAN_YAW_CAN1_ID:
              yawMotorReceive=(int16_t)(rx_data[0]<<8|rx_data[1]);
              break;
              default: {
                  break;
              }
          }
      }
  
      #endif
#elif defined(MINER)
    #ifdef MINER_GIMBAL_CHASSIS
        if (hcan == &BETWEEN_TWO_STM_CAN) {
            switch (rx_header.StdId) {
                case CAN_G_STM1_CAN_ID: {
                    betweenTwoSTMMessage.robotMode = (uint8_t)rx_data[0];
                    betweenTwoSTMMessage.switch_A = (uint8_t)rx_data[1];
                    betweenTwoSTMMessage.switch_B = (uint8_t)rx_data[2];
                    betweenTwoSTMMessage.keyboard_value = (int16_t)(rx_data[3]<<8|rx_data[4]);
                    betweenTwoSTMMessage.chassisOrArm = (uint8_t)rx_data[5];
                    betweenTwoSTMMessage.whetherKeyChange = (uint8_t)rx_data[6];
                    detect_hook(GIMBALSTM32_TOE);
                } break;
                case CAN_G_STM2_CAN_ID: {
                    betweenTwoSTMMessage.rc_ch[0] = (uint16_t)(rx_data[0]<<8|rx_data[1]);
                    betweenTwoSTMMessage.rc_ch[1] = (uint16_t)(rx_data[2]<<8|rx_data[3]);
                    betweenTwoSTMMessage.rc_ch[2] = (uint16_t)(rx_data[4]<<8|rx_data[5]);
                    betweenTwoSTMMessage.rc_ch[3] = (uint16_t)(rx_data[6]<<8|rx_data[7]);
                } break;
                case CAN_G_STM3_CAN_ID: {
                    betweenTwoSTMMessage.mouseX = (int16_t)(rx_data[0]<<8|rx_data[1]);
                    betweenTwoSTMMessage.mouseY = (int16_t)(rx_data[2]<<8|rx_data[3]);
                } break;
                default: {
                    break;
                }
            }
        }
      
        if (hcan == &CHASSIS_CAN) {
            switch (rx_header.StdId) {
                case CAN_3508_M1_ID:
                case CAN_3508_M2_ID:
                case CAN_3508_M3_ID:
                case CAN_3508_M4_ID: {
                    static uint8_t i = 0;
                    // get motor id
                    // 根据我们实际使用的修改
                    i = rx_header.StdId - CAN_3508_M1_ID + CHASSIS_LF_M;
                    GET_MOTOR_MEASURE(&motor_robot[i], rx_data);
                    detect_hook(i + CHASSIS_LF_M_TOE);
                    break;
                }
                default: {
                    break;
                }
            }
        }
        else if(hcan == &GIMBAL_CAMERA_CAN){
            switch (rx_header.StdId){
                case CAN_CAMERA_PITCH_ID:{
                        DM_GET_MOTOR_MEASURE(&DM_motor_robot[GIMBAL_CAMERA_PITCH_M-GIMBAL_ARM_M1], rx_data);
                        detect_hook(GIMBALS_CAMERA_PITCH_TOE);
                        break;
                }
                case CAN_CAMERA_YAW_ID:{
                        DM_GET_MOTOR_MEASURE(&DM_motor_robot[GIMBAL_CAMERA_YAW_M-GIMBAL_ARM_M1], rx_data);
                        detect_hook(GIMBALS_CAMERA_YAW_TOE);
                        break;
                }
                case CAN_CAMERA_LIFTING_ID:{
                    GET_MOTOR_MEASURE(&motor_robot[GIMBAL_CAMERA_LIFTING_M], rx_data);
                    detect_hook(GIMBALS_CAMERA_LIFTING_TOE);
                    break;
                }
                default: {
                        break;
                }
            }
        }
    #else
        if(hcan == &GIMBAL_ARM_CAN){
            switch (rx_header.StdId){
                case CAN_ARM_M1_MST_ID:{
                    DM_GET_MOTOR_MEASURE(&DM_motor_robot[GIMBAL_ARM_M1-GIMBAL_ARM_M1], rx_data);
                    detect_hook(ARM_M1_TOE);
                    break;
                }
                case CAN_ARM_M2_MST_ID:{
                    DM_GET_MOTOR_MEASURE(&DM_motor_robot[GIMBAL_ARM_M2-GIMBAL_ARM_M1], rx_data);
                    detect_hook(ARM_M2_TOE);
                    break;
                }
                case CAN_ARM_M3_MST_ID:
                case CAN_ARM_M4_MST_ID:
                case CAN_ARM_M5_MST_ID:
                case CAN_ARM_M6_MST_ID:{
                    static uint8_t i = 0;
                    // get motor id
                    // 根据我们实际使用的修改
                    i = rx_header.StdId - CAN_ARM_M1_MST_ID + GIMBAL_ARM_M1;
                    DM_GET_MOTOR_MEASURE(&DM_motor_robot[i-GIMBAL_ARM_M1], rx_data);
                    detect_hook(i+ARM_M1_TOE);
                    break;
                }
                default: {
                    break;
                }
            }
        }
        if(hcan == &ARM_LIFTING_CAN){
            switch (rx_header.StdId){
                case CAN_ARM_LIFTING_ID:{
                    GET_MOTOR_MEASURE(&motor_robot[GIMBAL_ARM_LIFTING_M], rx_data);
                    detect_hook(ARM_LIFTING_TOE);
                    break;
                }
                default:
                    break;
            }
        }
        if(hcan == &ARM_SERIAL_CAN){
            switch (rx_header.StdId){
                case CAN_ARM_SERIAL_RX_ID_1:{
                    test_miner_nuc++;
                    // for (uint8_t i = 2; i <= 6; i += 2) {
                    //     uint8_t temp = rx_data[i];
                    //     rx_data[i] = rx_data[i + 1];
                    //     rx_data[i + 1] = temp;
                    // }
                    SerialArm_down_decode(rx_data, &serialArmDownMessage1);
                    detect_hook(ARM_SERIAL_TOE);
                    break;
                }
                case CAN_ARM_SERIAL_RX_ID_4:{
                    SerialArm_down_decode(rx_data, &serialArmDownMessage4);
                    detect_hook(ARM_SERIAL_TOE);
                    break;
                }
                default:
                    break;
            }
        }
    #endif
#else
      #ifndef CAN_RECEIVE
      switch (rx_header.StdId) {
          case CAN_3508_M1_ID:
          case CAN_3508_M2_ID:
          case CAN_3508_M3_ID:
          case CAN_3508_M4_ID:
          case CAN_YAW_MOTOR_ID:
          case CAN_PIT_MOTOR_ID:
          case CAN_TRIGGER_MOTOR_ID: {
              static uint8_t i = 0;
              // get motor id
              // 根据我们实际使用的修改
              i = rx_header.StdId - CAN_3508_M1_ID;
              if ((hcan == &SHOOT_CAN) && (i == 0 || i == 1)) {
                  GET_MOTOR_MEASURE(&motor_robot[i+SHOOT_FRIC_L], rx_data);
                  detect_hook(SHOOT_FRIC_L_TOE + i);
                  break;
              }
  
              GET_MOTOR_MEASURE(&motor_robot[i], rx_data);
              detect_hook(CHASSIS_LF_M_TOE + i);
              break;
          }
  
          case CAN_FROM_NUC:{
              GET_NUC_MEASURE(&nuc_ctrl,rx_data);
          }
  
          default: {
              break;
          }
      }
      #else
        if(hcan == &SHOOT_CAN){
            switch (rx_header.StdId){
                case CAN_GIMBAL_ALL_ID:
                    pitchMotorReceive=(int16_t)(rx_data[2]<<8|rx_data[3]);
                    triggerMotorReceive=(int16_t)(rx_data[4]<<8|rx_data[5]);
                    break;
                case CAN_SHOOT_ALL_ID:
                    shootMotorReceive=(int16_t)(rx_data[0]<<8|rx_data[1]);
                    break;
                default: {
                    break;
                }
            }
        }else{
            switch (rx_header.StdId){
                case CAN_YAW_CAN1_ID:
                    yawMotorReceive=(int16_t)(rx_data[0]<<8|rx_data[1]);
                    break;
                default: {
                    break;
                }
          }
      }
  
      #endif
    
  #endif
    }

#ifdef MINER

    /**
     * @brief  通过CAN总线发送板间通信数据帧1
     * @param  robotMode: 机器人模式
     * @param  switch_A: 开关A状态
     * @param  switch_B: 开关B状态
     * @param  keyboard_value: 键盘键值
     * @param  chassisOrArm: 底盘或机械臂控制标志
     * @param  whetherKeyChange: 键盘状态是否改变
     * @retval None
     */
    void CAN_cmd_betweentwoSTM1(uint8_t robotMode, uint8_t switch_A, uint8_t switch_B, int16_t keyboard_value, uint8_t chassisOrArm, uint8_t whetherKeyChange)
    {
        uint32_t send_mail_box;
        can_tx_message.StdId = CAN_G_STM1_CAN_ID;
        can_tx_message.IDE = CAN_ID_STD;
        can_tx_message.RTR = CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        can_send_data[0] = robotMode;
        can_send_data[1] = switch_A;
        can_send_data[2] = switch_B;
        can_send_data[3] = keyboard_value >> 8;
        can_send_data[4] = keyboard_value;
        can_send_data[5] = chassisOrArm;
        can_send_data[6] = whetherKeyChange;
        can_send_data[7] = 0;
        HAL_CAN_AddTxMessage(&BETWEEN_TWO_STM_CAN, &can_tx_message, can_send_data, &send_mail_box);
    }

    /**
     * @brief  通过CAN总线发送板间通信数据帧2
     * @param  rc_ch1: 遥控器通道1的值
     * @param  rc_ch2: 遥控器通道2的值
     * @param  rc_ch3: 遥控器通道3的值
     * @param  rc_ch4: 遥控器通道4的值
     * @retval None
     */
    void CAN_cmd_betweentwoSTM2(int16_t rc_ch1, int16_t rc_ch2, int16_t rc_ch3, int16_t rc_ch4)
    {
        uint32_t send_mail_box;
        can_tx_message.StdId = CAN_G_STM2_CAN_ID;
        can_tx_message.IDE = CAN_ID_STD;
        can_tx_message.RTR = CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        can_send_data[0] = rc_ch1 >> 8;
        can_send_data[1] = rc_ch1;
        can_send_data[2] = rc_ch2 >> 8;
        can_send_data[3] = rc_ch2;
        can_send_data[4] = rc_ch3 >> 8;
        can_send_data[5] = rc_ch3;
        can_send_data[6] = rc_ch4 >> 8;
        can_send_data[7] = rc_ch4;
        HAL_CAN_AddTxMessage(&BETWEEN_TWO_STM_CAN, &can_tx_message, can_send_data, &send_mail_box);
    }

    /**
     * @brief  通过CAN总线发送板间通信数据帧3
     * @param  mouseX: 鼠标X移动值
     * @param  mouseY: 鼠标Y移动值
     * @retval None
     */
    void CAN_cmd_betweentwoSTM3(int16_t mouseX, int16_t mouseY){
        uint32_t send_mail_box;
        can_tx_message.StdId = CAN_G_STM3_CAN_ID;
        can_tx_message.IDE = CAN_ID_STD;
        can_tx_message.RTR = CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        can_send_data[0] = mouseX >> 8;
        can_send_data[1] = mouseX;
        can_send_data[2] = mouseY >> 8;
        can_send_data[3] = mouseY;
        can_send_data[4] = 0;
        can_send_data[5] = 0;
        can_send_data[6] = 0;
        can_send_data[7] = 0;
        HAL_CAN_AddTxMessage(&BETWEEN_TWO_STM_CAN, &can_tx_message, can_send_data, &send_mail_box);
    }

    void CAN_cmd_serialArmUp(SerialArm_up_formated_t* serialArmUpFormatedMessage){
    
        uint32_t send_mail_box;
        can_tx_message.StdId = CAN_ARM_SERIAL_TX_ID;
        can_tx_message.IDE = CAN_ID_STD;
        can_tx_message.RTR = CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;

        can_send_data[0] = serialArmUpFormatedMessage->x;
        can_send_data[1] = serialArmUpFormatedMessage->y;
        can_send_data[2] = serialArmUpFormatedMessage->z;
        can_send_data[3] = serialArmUpFormatedMessage->roll;
        can_send_data[5] = serialArmUpFormatedMessage->pitch >> 8;
        can_send_data[4] = serialArmUpFormatedMessage->pitch;
        can_send_data[7] = serialArmUpFormatedMessage->yaw >> 8;
        can_send_data[6] = serialArmUpFormatedMessage->yaw;
        HAL_CAN_AddTxMessage(&ARM_SERIAL_CAN, &can_tx_message, can_send_data, &send_mail_box);
    }

    void CAN_cmd_serialArmUp_1(SerialArm_down_formated_t* serialArmUpFormatedMessage){
    
        uint32_t send_mail_box;
        can_tx_message.StdId = CAN_ARM_SERIAL_TX_ID_1;
        can_tx_message.IDE = CAN_ID_STD;
        can_tx_message.RTR = CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;

        can_send_data[0] = 0;
        can_send_data[1] = 0;
        can_send_data[2] = serialArmUpFormatedMessage->joint14 >> 8;
        can_send_data[3] = serialArmUpFormatedMessage->joint14;
        can_send_data[5] = serialArmUpFormatedMessage->joint25 >> 8;
        can_send_data[4] = serialArmUpFormatedMessage->joint25;
        can_send_data[7] = serialArmUpFormatedMessage->joint36 >> 8;
        can_send_data[6] = serialArmUpFormatedMessage->joint36;
        HAL_CAN_AddTxMessage(&ARM_SERIAL_CAN, &can_tx_message, can_send_data, &send_mail_box);
    }

    void CAN_cmd_serialArmUp_2(SerialArm_down_formated_t* serialArmUpFormatedMessage){
    
        uint32_t send_mail_box;
        can_tx_message.StdId = CAN_ARM_SERIAL_TX_ID_2;
        can_tx_message.IDE = CAN_ID_STD;
        can_tx_message.RTR = CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;

        can_send_data[0] = 0;
        can_send_data[1] = 0;
        can_send_data[2] = serialArmUpFormatedMessage->joint14 >> 8;
        can_send_data[3] = serialArmUpFormatedMessage->joint14;
        can_send_data[5] = serialArmUpFormatedMessage->joint25 >> 8;
        can_send_data[4] = serialArmUpFormatedMessage->joint25;
        can_send_data[7] = serialArmUpFormatedMessage->joint36 >> 8;
        can_send_data[6] = serialArmUpFormatedMessage->joint36;
        HAL_CAN_AddTxMessage(&ARM_SERIAL_CAN, &can_tx_message, can_send_data, &send_mail_box);
    }

    void CAN_cmd_camera_motor_enable(uint16_t motor_id){
        uint32_t send_mail_box;
        can_tx_message.StdId = motor_id + 0x100;//位置速度模式偏移量0x100
        can_tx_message.IDE=CAN_ID_STD;
        can_tx_message.RTR=CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        
        can_send_data[0] = 0xff;
        can_send_data[1] = 0xff;
        can_send_data[2] = 0xff;
        can_send_data[3] = 0xff;
        can_send_data[4] = 0xff;
        can_send_data[5] = 0xff;
        can_send_data[6] = 0xff;
        can_send_data[7] = 0xfc;                                             
        HAL_CAN_AddTxMessage(&GIMBAL_CAMERA_CAN, &can_tx_message, can_send_data, &send_mail_box);  
    }

    /// @brief  机械臂达妙电机使能
    /// @param motor_id 机械臂电机编号，从根部到末端依次为1~6
    /// @param ctrl_mode 控制模式，MIT模式为0，位置速度模式0x100，速度模式0x200，力位混控模式0x300
    uint8_t CAN_cmd_arm_motor_enable(uint16_t motor_id, uint16_t ctrl_mode){
        uint32_t send_mail_box;
        can_tx_message.StdId = motor_id + ctrl_mode;
        can_tx_message.IDE=CAN_ID_STD;
        can_tx_message.RTR=CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        
        can_send_data[0] = 0xff;
        can_send_data[1] = 0xff;
        can_send_data[2] = 0xff;
        can_send_data[3] = 0xff;
        can_send_data[4] = 0xff;
        can_send_data[5] = 0xff;
        can_send_data[6] = 0xff;
        can_send_data[7] = 0xfc;                                             
        HAL_StatusTypeDef status = HAL_CAN_AddTxMessage(&GIMBAL_ARM_CAN, &can_tx_message, can_send_data, &send_mail_box);  
        return (status != HAL_OK) ? 1 : 0;
    }

    /// @brief 达妙电机写寄存器参数函数，寄存器中数据易失，需要每次上电后重新发送，该函数可用于每次上电后向寄存器写入控制模式
    /// @param motor_id 电机ID
    /// @param rid 寄存器地址
    void CAN_cmd_arm_motor_write_reg(uint16_t motor_id, uint8_t rid, uint8_t d0, uint8_t d1, uint8_t d2, uint8_t d3){     

        uint8_t can_id_l = motor_id & 0xFF;       // 低 8 位
        uint8_t can_id_h = (motor_id >> 8) & 0x07; // 高 3 位
    
        uint32_t send_mail_box;
        can_tx_message.StdId = 0x7FF; // 达妙电机广播id
        can_tx_message.IDE=CAN_ID_STD;
        can_tx_message.RTR=CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;

        // can_send_data[0] = can_id_l;
        // can_send_data[1] = can_id_h;
        // can_send_data[2] = 0x55;
        // can_send_data[3] = rid;
        // can_send_data[4] = d0;
        // can_send_data[5] = d1;
        // can_send_data[6] = d2;
        // can_send_data[7] = d3;
        
        uint8_t send_data[8] = {can_id_l, can_id_h, 0x55, rid, d0, d1, d2, d3};
                                               
        HAL_CAN_AddTxMessage(&GIMBAL_ARM_CAN, &can_tx_message, send_data, &send_mail_box);
        // HAL_CAN_AddTxMessage(&GIMBAL_ARM_CAN, &can_tx_message, can_send_data, &send_mail_box);   
    }
  
    void CAN_cmd_arm_motor_vel(uint16_t motor_id, fp32 pos, fp32 vel){     
        uint16_t id;
        uint8_t *pbuf, *vbuf;
        
        id = motor_id + 0x100;//位置速度模式偏移量0x100
        pbuf=(uint8_t*)&pos;
        vbuf=(uint8_t*)&vel;
    
        uint32_t send_mail_box;
        can_tx_message.StdId = id;
        can_tx_message.IDE=CAN_ID_STD;
        can_tx_message.RTR=CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        
        can_send_data[0] = *pbuf;
        can_send_data[1] = *(pbuf+1);
        can_send_data[2] = *(pbuf+2);
        can_send_data[3] = *(pbuf+3);
        can_send_data[4] = *vbuf;
        can_send_data[5] = *(vbuf+1);
        can_send_data[6] = *(vbuf+2);
        can_send_data[7] = *(vbuf+3);                                               
        HAL_CAN_AddTxMessage(&GIMBAL_ARM_CAN, &can_tx_message, can_send_data, &send_mail_box);  
    }
    
    /// @brief MIT模式控制帧
    uint8_t CAN_cmd_arm_motor_MIT(uint16_t motor_id, DM_motor_tmp tmp, fp32 pos, fp32 vel, fp32 kp, fp32 kd, fp32 tor){     
        uint16_t id;
        uint16_t pos_tmp, vel_tmp, kp_tmp, kd_tmp, tor_tmp;

        static const fp32 arm_kp_min = 0.0f; // 机械臂KP KD限制，用于MIT模式的转换函数，数值来源于官方手册
        static const fp32 arm_kp_max = 500.0f;
        static const fp32 arm_kd_min = 0.0f;
        static const fp32 arm_kd_max = 5.0f;
        
        id = motor_id;
        pos_tmp = float_to_uint(pos, -tmp.PMAX, tmp.PMAX, 16);
        vel_tmp = float_to_uint(vel, -tmp.VMAX, tmp.VMAX, 12);
        tor_tmp = float_to_uint(tor, -tmp.TMAX, tmp.TMAX, 12);
        kp_tmp  = float_to_uint(kp,  arm_kp_min, arm_kp_max, 12);
        kd_tmp  = float_to_uint(kd,  arm_kd_min, arm_kd_max, 12);
    
        uint32_t send_mail_box;
        can_tx_message.StdId=id;
        can_tx_message.IDE=CAN_ID_STD;
        can_tx_message.RTR=CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        
        can_send_data[0] = (pos_tmp >> 8);
        can_send_data[1] = pos_tmp;
        can_send_data[2] = (vel_tmp >> 4);
        can_send_data[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8);
        can_send_data[4] = kp_tmp;
        can_send_data[5] = (kd_tmp >> 4);
        can_send_data[6] = ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
        can_send_data[7] = tor_tmp;            

        HAL_StatusTypeDef status = HAL_CAN_AddTxMessage(&GIMBAL_ARM_CAN, &can_tx_message, can_send_data, &send_mail_box);
        return (status != HAL_OK) ? 1 : 0;
    }

    /// @brief 达妙电机错误清除函数
    /// @param motor_id 电机ID
    /// @param mode_id 模式ID，MIT模式偏移0x00，位置速度模式偏移0x100，速度模式偏移0x200，力位混控模式偏移0x300
    void CAN_cmd_arm_motor_clear_err(uint16_t motor_id, uint16_t mode_id){     

        uint16_t id = motor_id + mode_id;
    
        uint32_t send_mail_box;
        can_tx_message.StdId=id;
        can_tx_message.IDE=CAN_ID_STD;
        can_tx_message.RTR=CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        
        can_send_data[0] = 0xFF;
        can_send_data[1] = 0xFF;
        can_send_data[2] = 0xFF;
        can_send_data[3] = 0xFF;
        can_send_data[4] = 0xFF;
        can_send_data[5] = 0xFF;
        can_send_data[6] = 0xFF;
        can_send_data[7] = 0xFB;      

        HAL_CAN_AddTxMessage(&GIMBAL_ARM_CAN, &can_tx_message, can_send_data, &send_mail_box);  
    }

    /// @brief  机械臂铰链电机控制
    /// @param motor1 铰链电机电压
    void CAN_cmd_arm_lifting(int16_t motor1){
        uint32_t send_mail_box;
        can_tx_message.StdId = CAN_LIFTING_ALL_ID;
        can_tx_message.IDE = CAN_ID_STD;
        can_tx_message.RTR = CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        can_send_data[0] = motor1 >> 8;
        can_send_data[1] = motor1;
        can_send_data[2] = 0;
        can_send_data[3] = 0;
        can_send_data[4] = 0;
        can_send_data[5] = 0;
        can_send_data[6] = 0;
        can_send_data[7] = 0;
    
        HAL_CAN_AddTxMessage(&ARM_LIFTING_CAN, &can_tx_message, can_send_data, &send_mail_box);
    }

    void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4) {
        uint32_t send_mail_box;
        can_tx_message.StdId = CAN_CHASSIS_ALL_ID;
        can_tx_message.IDE = CAN_ID_STD;
        can_tx_message.RTR = CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        can_send_data[0] = motor1 >> 8;
        can_send_data[1] = motor1;
        can_send_data[2] = motor2 >> 8;
        can_send_data[3] = motor2;
        can_send_data[4] = motor3 >> 8;
        can_send_data[5] = motor3;
        can_send_data[6] = motor4 >> 8;
        can_send_data[7] = motor4;
    
        HAL_CAN_AddTxMessage(&CHASSIS_CAN, &can_tx_message, can_send_data, &send_mail_box);
    }
    
    void CAN_cmd_camera_pitch(uint16_t motor_id, fp32 pos, fp32 vel) {
        uint32_t send_mail_box;
        uint8_t *pbuf, *vbuf;
        
        pbuf=(uint8_t*)&pos;
        vbuf=(uint8_t*)&vel;
    
        can_tx_message.StdId=CAN_CAMERA_PITCH_ID;
        can_tx_message.IDE=CAN_ID_STD;
        can_tx_message.RTR=CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        
        can_send_data[0] = *pbuf;
        can_send_data[1] = *(pbuf+1);
        can_send_data[2] = *(pbuf+2);
        can_send_data[3] = *(pbuf+3);
        can_send_data[4] = *vbuf;
        can_send_data[5] = *(vbuf+1);
        can_send_data[6] = *(vbuf+2);
        can_send_data[7] = *(vbuf+3);  
        HAL_CAN_AddTxMessage(&GIMBAL_CAMERA_CAN, &can_tx_message, can_send_data, &send_mail_box);
    }
    
    void CAN_cmd_camera_yaw(uint16_t motor_id, fp32 pos, fp32 vel) {
        uint32_t send_mail_box;
        uint8_t *pbuf, *vbuf;
        
        pbuf=(uint8_t*)&pos;
        vbuf=(uint8_t*)&vel;
    
        can_tx_message.StdId=CAN_CAMERA_YAW_ID;
        can_tx_message.IDE=CAN_ID_STD;
        can_tx_message.RTR=CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        
        can_send_data[0] = *pbuf;
        can_send_data[1] = *(pbuf+1);
        can_send_data[2] = *(pbuf+2);
        can_send_data[3] = *(pbuf+3);
        can_send_data[4] = *vbuf;
        can_send_data[5] = *(vbuf+1);
        can_send_data[6] = *(vbuf+2);
        can_send_data[7] = *(vbuf+3);  
        HAL_CAN_AddTxMessage(&GIMBAL_CAMERA_CAN, &can_tx_message, can_send_data, &send_mail_box);
    }
    
    void CAN_cmd_camera_lifting(int16_t motor2){
        uint32_t send_mail_box;
        can_tx_message.StdId = CAN_LIFTING_ALL_ID;
        can_tx_message.IDE = CAN_ID_STD;
        can_tx_message.RTR = CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        can_send_data[0] = 0;
        can_send_data[1] = 0;
        can_send_data[2] = motor2 >> 8;
        can_send_data[3] = motor2;
        can_send_data[4] = 0;
        can_send_data[5] = 0;
        can_send_data[6] = 0;
        can_send_data[7] = 0;
    
        HAL_CAN_AddTxMessage(&GIMBAL_CAMERA_CAN, &can_tx_message, can_send_data, &send_mail_box);
    }

#else
    #ifndef HERO
    void CAN_cmd_gimbal(int16_t pitch, int16_t shoot) {
        uint32_t send_mail_box;
        can_tx_message.StdId = CAN_GIMBAL_ALL_ID;
        can_tx_message.IDE = CAN_ID_STD;
        can_tx_message.RTR = CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        can_send_data[0] = 0;
        can_send_data[1] = 0;
        can_send_data[2] = (pitch >> 8);
        can_send_data[3] = pitch;
        can_send_data[4] = (shoot >> 8);
        can_send_data[5] = shoot;
        can_send_data[6] = 0;
        can_send_data[7] = 0;
        HAL_CAN_AddTxMessage(&GIMBAL_CAN, &can_tx_message, can_send_data, &send_mail_box);
    }

    void CAN_cmd_shoot(int16_t motor5, int16_t motor6) {
        uint32_t send_mail_box;
        can_tx_message.StdId = CAN_SHOOT_ALL_ID;
        can_tx_message.IDE = CAN_ID_STD;
        can_tx_message.RTR = CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        can_send_data[0] = (motor5 >> 8);
        can_send_data[1] = motor5;
        can_send_data[2] = (motor6 >> 8);
        can_send_data[3] = motor6;
        can_send_data[4] = 0;
        can_send_data[5] = 0;
        can_send_data[6] = 0;
        can_send_data[7] = 0;
        HAL_CAN_AddTxMessage(&SHOOT_CAN, &can_tx_message, can_send_data, &send_mail_box);
    }
    #else
    void CAN_cmd_gimbal(int16_t pitch) {
        uint32_t send_mail_box;
        can_tx_message.StdId = CAN_GIMBAL_ALL_ID;
        can_tx_message.IDE = CAN_ID_STD;
        can_tx_message.RTR = CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        can_send_data[0] = 0;
        can_send_data[1] = 0;
        can_send_data[2] = (pitch >> 8);
        can_send_data[3] = pitch;
        can_send_data[4] = 0;
        can_send_data[5] = 0;
        can_send_data[6] = 0;
        can_send_data[7] = 0;
        HAL_CAN_AddTxMessage(&GIMBAL_CAN, &can_tx_message, can_send_data, &send_mail_box);
    }

    void CAN_cmd_shoot(int16_t motor5, int16_t motor6,int16_t shoot) {
        uint32_t send_mail_box;
        can_tx_message.StdId = CAN_SHOOT_ALL_ID;
        can_tx_message.IDE = CAN_ID_STD;
        can_tx_message.RTR = CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        can_send_data[0] = (motor5 >> 8);
        can_send_data[1] = motor5;
        can_send_data[2] = (motor6 >> 8);
        can_send_data[3] = motor6;
        can_send_data[4] = 0;
        can_send_data[5] = 0;
        can_send_data[6] = 0;
        can_send_data[7] = 0;
        HAL_CAN_AddTxMessage(&SHOOT_CAN, &can_tx_message, can_send_data, &send_mail_box);

        can_tx_message.StdId = CAN_SHOOT_TRIGGER_ID;
        can_tx_message.IDE = CAN_ID_STD;
        can_tx_message.RTR = CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        can_send_data[0] = 0;
        can_send_data[1] = 0;
        can_send_data[2] = 0;
        can_send_data[3] = 0;
        can_send_data[4] = (shoot >> 8);
        can_send_data[5] = shoot;
        can_send_data[6] = 0;
        can_send_data[7] = 0;
        HAL_CAN_AddTxMessage(&CHASSIS_CAN, &can_tx_message, can_send_data, &send_mail_box);
    }
    #endif
    
    void CAN_cmd_yaw(int16_t yaw) {
        uint32_t send_mail_box;
        can_tx_message.StdId = CAN_YAW_CAN1_ID;
        can_tx_message.IDE = CAN_ID_STD;
        can_tx_message.RTR = CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        can_send_data[0] = (yaw >> 8);
        can_send_data[1] = yaw;
        can_send_data[2] = 0;
        can_send_data[3] = 0;
        can_send_data[4] = 0;
        can_send_data[5] = 0;
        can_send_data[6] = 0;
        can_send_data[7] = 0;
        HAL_CAN_AddTxMessage(&CHASSIS_CAN, &can_tx_message, can_send_data, &send_mail_box);
    }
    
    void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4) {
        uint32_t send_mail_box;
        can_tx_message.StdId = CAN_CHASSIS_ALL_ID;
        can_tx_message.IDE = CAN_ID_STD;
        can_tx_message.RTR = CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        can_send_data[0] = motor1 >> 8;
        can_send_data[1] = motor1;
        can_send_data[2] = motor2 >> 8;
        can_send_data[3] = motor2;
        can_send_data[4] = motor3 >> 8;
        can_send_data[5] = motor3;
        can_send_data[6] = motor4 >> 8;
        can_send_data[7] = motor4;
    
        HAL_CAN_AddTxMessage(&CHASSIS_CAN, &can_tx_message, can_send_data, &send_mail_box);
    }

    #ifdef SENTRY
    void CAN_cmd_shift(int16_t motor) {
        uint32_t send_mail_box;
        can_tx_message.StdId = CAN_SHOOT_ALL_ID;
        can_tx_message.IDE = CAN_ID_STD;
        can_tx_message.RTR = CAN_RTR_DATA;
        can_tx_message.DLC = 0x08;
        can_send_data[0] = 0;
        can_send_data[1] = 0;
        can_send_data[2] = 0;
        can_send_data[3] = 0;
        can_send_data[4] = motor >> 8;
        can_send_data[5] = motor;
        can_send_data[6] = 0;
        can_send_data[7] = 0;
        HAL_CAN_AddTxMessage(&SHOOT_CAN, &can_tx_message, can_send_data, &send_mail_box);
    }
    #endif

#endif
  
  const motor_measure_t *get_motor_measure_point(uint8_t i)
  {
      return &motor_robot[i];
  }
  
  #ifdef MINER
  betweenTwoSTM_t* get_between_two_STM_message_point(void) {
      return &betweenTwoSTMMessage;
  }

  const SerialArm_down_t* get_arm_serial_down_message_point_1(void){
      return &serialArmDownMessage1;
  }

  const SerialArm_down_t* get_arm_serial_down_message_point_4(void){
    return &serialArmDownMessage4;
}
  
  const DM_motor_measure_t *get_DM_motor_measure_point(uint8_t i)
  {
      return &DM_motor_robot[i-GIMBAL_ARM_M1];//减去虚拟ID偏移量
  }
  
  /// @brief MIT 命令采用浮点数据等比例转换成整数发送到驱动器，驱动器再将接收到的整数等比例转换成浮点数数据 。 这部分转换使用到 uint_to_float 、float_to_uint 两个转换函数进行转换
  int32_t float_to_uint(fp32 x_float, fp32 x_min, fp32 x_max, int32_t bits)
  {
      /* Converts a float to an unsigned int, given range and number of bits */
      float span = x_max - x_min;
      float offset = x_min;
      return (int) ((x_float-offset)*((float)((1<<bits)-1))/span);
  }
  
  fp32 uint_to_float(int32_t x_int, fp32 x_min, fp32 x_max, int32_t bits)//用于DM系列电机接受数据的处理
  {
      /* converts unsigned int to float, given range and number of bits */
      float span = x_max - x_min;
      float offset = x_min;
      return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
  }
  #endif
  
  #ifdef USE_CAN
  const NUC_can_cmd_decoded_t *get_nuc_control_point(void)
  {
      return (const NUC_can_cmd_decoded_t*)&nuc_ctrl;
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
  
  int found_armor(void)
  {
      if(toe_is_error(MINI_PC_TOE))
          return 0;
			#ifdef MINER
					return 1;
			#else
            return nuc_ctrl.found;
			#endif
  }
  
  // int found_armorUp(void)
  // {
  //     if(toe_is_error(MINI_PC_TOE))
  //         return 0;
  //     if(nuc_ctrl.shootUp == 1)
  //         return 1;
  //     else
  //         return 0;
  // }
  
  
  /*********************************发送任务***************************************************/
  
  #define ROBOT_NUC_TASK_INIT_TIME 1000  // 1000ms初始化
  #define ROBOT_NUC_TASK_TIME 1000  // 1000ms执行一次
  
  #define CAN_TO_NUC 0x006
  
  static uint8_t sendToNuc[8];
  
  #ifdef SENTRY
  void CAN_cmd_nuc(void) {
      uint32_t send_mail_box;   
      can_tx_message.StdId = CAN_TO_NUC;
      can_tx_message.IDE = CAN_ID_STD;
      can_tx_message.RTR = CAN_RTR_DATA;
      can_tx_message.DLC = 0x08;
      sendToNuc[0] = ((get_bullet_remaining()<<1) | (get_centerGain()))>>8;
      sendToNuc[1] = (get_bullet_remaining()<<1) | (get_centerGain());
      sendToNuc[2] = ((get_stage_remaining_time()<<3) | (get_game_progress()))>>8;
      sendToNuc[3] = (get_stage_remaining_time()<<3) | (get_game_progress());
      sendToNuc[4] = get_current_HP();
      sendToNuc[5] = get_maximum_HP();
      sendToNuc[6] = get_red_HP();
      sendToNuc[7] = get_blue_HP();
      HAL_CAN_AddTxMessage(&CHASSIS_CAN, &can_tx_message, sendToNuc, &send_mail_box);
  }
  #endif
  #ifdef SENTRY_CHASSIS
  void to_nuc_send_task(void const *pvParameters)
  {
      osDelay(ROBOT_NUC_TASK_INIT_TIME);
      while(1)
      {
          
          CAN_cmd_nuc();
          osDelay(ROBOT_NUC_TASK_TIME);
      }   
  }
  #endif
  #endif
  
  #ifdef OLED_CAN_RECEIVE
  void oled_can_receive(void){
      OLED_printf(0,0,"vx:%d vy:%d w:%d yaw:%d pitch:%d shoot:%d found:%d",
                      nuc_ctrl.vx,nuc_ctrl.vy,nuc_ctrl.w,
                      nuc_ctrl.delta_yaw,nuc_ctrl.delta_pitch,
                      nuc_ctrl.shoot,nuc_ctrl.found);
  }
  #endif
  
  
/// @brief 编码函数
void encode_serial(NUC_can_cmd_decoded_t* input, uint8_t output[8])
{
    Encoded_datas edata;
    edata.vx = LIMIT_INSIDE(MAP(input->vx, -1.5, 1.5, -INT8_MAX, INT8_MAX), -INT8_MAX, INT8_MAX); 
    edata.vy = LIMIT_INSIDE(MAP(input->vy, -1.5, 1.5, -INT8_MAX, INT8_MAX), -INT8_MAX, INT8_MAX);
    edata.w = LIMIT_INSIDE(MAP(input->w, -5, 5, -INT8_MAX, INT8_MAX), -INT8_MAX, INT8_MAX);

    edata.delta_pitch = LIMIT_INSIDE(MAP(input->pitch, -0.3, 0.3, -INT8_MAX, INT8_MAX), -INT8_MAX, INT8_MAX);
    // edata.yawshoot = ((int16_t)(MAP(input->yaw, -1.0, 1.0, -INT15_MAX, INT15_MAX)) << 1) | (input->shoot & 0x1); // 取yaw的15位放在前面，取shoot的1位放在后面，注意MAP的输出是float，需要转为int16_t才能 << 1
    
    memcpy(output,&edata,8);
}

#define int8_t2float(x) ((float)x/0x7F)
/// @brief 解码函数 
void decode_serial(uint8_t datas[8], NUC_can_cmd_decoded_t* output)
{
    Encoded_datas *edata_p = (Encoded_datas*)datas;
    // memcpy(&edata,datas,8);
    
    output->vx = MAP(edata_p->vx, -INT8_MAX, INT8_MAX, -1.5, 1.5); // 这里不知道为什么映射到 -1.5~1.5了
    output->vy = MAP(edata_p->vy, -INT8_MAX, INT8_MAX, -1.5, 1.5);
    output->w = MAP(edata_p->w, -INT8_MAX, INT8_MAX, -5, 5);
    output->pitch = MAP(edata_p->delta_pitch, -INT8_MAX, INT8_MAX, -0.3, 0.3);
    output->yaw = MAP(edata_p->delta_yaw, -INT14_MAX, INT14_MAX, -1.0, 1.0);
    output->found = edata_p->found;
    output->shoot = edata_p->shoot;
   // output->yaw = (edata_p->yawshoot >> 1) & 0x7FFF;
    //output->shoot = edata_p->yawshoot & 0x1;
}

/**
 * @brief  编码SerialArm_down_t
 * @param  input: 浮点数表示的待编码关节数据
 * @param  data: 编码后的整型数据
 * @retval None
 */
void SerialArm_down_encode(SerialArm_down_t input, SerialArm_down_formated_t data)
{

    data.state = input.state;
    data.joint0_or_reserved = (int8_t)CLIP_AND_MAP_TO_RANGE(input.joint0_or_reserved, PI, INT8_MAX);
    data.joint14 = (int16_t)CLIP_AND_MAP_TO_RANGE(input.joint14, PI, INT16_MAX);
    data.joint25 = (int16_t)CLIP_AND_MAP_TO_RANGE(input.joint25, PI, INT16_MAX);
    data.joint36 = (int16_t)CLIP_AND_MAP_TO_RANGE(input.joint36, PI, INT16_MAX);

    // memcpy(data_formated, &data, sizeof(SerialArm_down_formated_t));
}

/**
 * @brief  编码SerialArm_down_t
 * @param  input: 浮点数表示的待编码关节数据
 * @param  data: 编码后的整型数据 
 * @retval None
 */
void SerialArm_up_angle_encode(SerialArm_down_t input, SerialArm_down_formated_t data)
{

    data.state = input.state;
    data.joint0_or_reserved = (int8_t)CLIP_AND_MAP_TO_RANGE(input.joint0_or_reserved, PI, INT8_MAX);
    data.joint14 = (int16_t)CLIP_AND_MAP_TO_RANGE(input.joint14, PI, INT16_MAX);
    data.joint25 = (int16_t)CLIP_AND_MAP_TO_RANGE(input.joint25, PI, INT16_MAX);
    data.joint36 = (int16_t)CLIP_AND_MAP_TO_RANGE(input.joint36, PI, INT16_MAX);

    // memcpy(data_formated, &data, sizeof(SerialArm_down_formated_t));
}

/**
 * @brief  将接收到的串口数据解码到 SerialArm_down_t
 * @param  data_formated: 接收到的原始字节数据
 * @param  output: 解码后的浮点数据
 * @retval None
 */
void SerialArm_down_decode(uint8_t* data_formated, SerialArm_down_t *output)
{
    SerialArm_down_formated_t data;
    memcpy(&data, data_formated, sizeof(SerialArm_down_formated_t));

    output->state = data.state;
    output->joint0_or_reserved = (float)data.joint0_or_reserved * PI / INT8_MAX;
    output->joint14 = (float)data.joint14 * PI / INT16_MAX;
    output->joint25 = (float)data.joint25 * PI / INT16_MAX;
    output->joint36 = (float)data.joint36 * PI / INT16_MAX;
}

/**
 * @brief  编码 Pose 结构体
 * @param  input: 待编码姿态数据（浮点）
 * @param  data: 编码后整型数据
 * @retval None
 */
void SerialArm_up_encode(Pose input, SerialArm_up_formated_t* data)
{
    // SerialArm_up_formated_t data;
    data->x = (int8_t)CLIP_AND_MAP_TO_RANGE(input.x, 700.0f, INT8_MAX);
    data->y = (int8_t)CLIP_AND_MAP_TO_RANGE(input.y, 700.0f, INT8_MAX);
    data->z = (int8_t)CLIP_AND_MAP_TO_RANGE(input.z, 700.0f, INT8_MAX);
    data->roll = (int8_t)CLIP_AND_MAP_TO_RANGE(input.roll, PI, INT8_MAX);
    data->pitch = (int16_t)CLIP_AND_MAP_TO_RANGE(input.pitch, PI, INT16_MAX);
    data->yaw = (int16_t)CLIP_AND_MAP_TO_RANGE(input.yaw, PI, INT16_MAX);

    // memcpy(data_formated, &data, sizeof(SerialArm_up_formated_t));
}

/**
 * @brief  解码SerialArm_up_formated_t
 * @param  data: 编码后整型姿态数据
 * @param  output: 解码后浮点数位姿数据
 * @retval None
 */
void SerialArm_up_decode(SerialArm_up_formated_t data, Pose *output)
{
    // SerialArm_up_formated_t data;
    // memcpy(&data, data_formated, sizeof(SerialArm_up_formated_t));

    output->x = (float)data.x * 700.0f / INT8_MAX;
    output->y = (float)data.y * 700.0f / INT8_MAX;
    output->z = (float)data.z * 700.0f / INT8_MAX;
    output->roll = (float)data.roll * PI / INT8_MAX;
    output->pitch = (float)data.pitch * PI / INT16_MAX;
    output->yaw = (float)data.yaw * PI / INT16_MAX;
}