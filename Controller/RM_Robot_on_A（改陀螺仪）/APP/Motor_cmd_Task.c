#include "Motor_cmd_Task.h"
#include "Power_cmd_Task.h"
#include "main.h"
#include "cmsis_os.h"
#include "bsp_can.h"
#include "adc.h"
#include "usb_device.h"
#include "math.h"
#include "rm_referee.h"
#include "referee_task.h"
#include "crc_ref.h"

float if_zero=0;
union{
	uint8_t Data[4];
	float X_Lenth;
}X_Data;

union{
	uint8_t Data[4];
	float Y_Lenth;
}Y_Data;

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
extern __IO uint16_t ADC_Value[2]; 
extern Move_cmd X,Y;
Receive_Data Data;
extern Gyro_measure_t XYZ;
int test = 0;
int DMAtest = -1;
int key1 = 0;
int key2 = 0;
int key3 = 0;
int key4 = 0;
int key5 = 0;
int key6 = 0;
extern int key7;        //�����ϵİ���
extern int wheel_num;   //����
unsigned char tail[4] = {0x00, 0x00, 0x80, 0x7f};
int ADC_1=0;//IN8
int ADC_2=0;//IN9

static void Data_Concatenation(uint8_t *data, uint16_t data_lenth);

Controller_t tx_data; // �Զ�����������͵�����

void Motor_cmd_task(void const * argument)
{

//	referee_data = Referee_Interactive_init(&huart3,&ui_data); // ����ϵͳ��ʼ��
	for(;;){
		test++;

		static uint8_t data[CONTR_DATA_LENGTH] = {0};
		static TickType_t xLastWakeTime;
		HAL_ADC_Start_DMA(&hadc1,(uint32_t*)ADC_Value,2); 	//ADC接受摇杆信号
		
		X_Data.X_Lenth = X.true_now;
		Y_Data.Y_Lenth = Y.true_now;
		ADC_1 = ADC_Value[0];
		ADC_2 = ADC_Value[1];
		
		data[0] = (uint8_t)(key1*128 + key2*64 + key3*32 + key4*16 + key5*8 + key6*4 + key7*2);			
		data[1] = (uint8_t)((int)(XYZ.yaw/180.0f * 32768)/256);
		data[2] = (uint8_t)((int)(XYZ.yaw/180.0f * 32768)%256);
		data[3] = (uint8_t)((int)(XYZ.roll/180.0f * 32768)/256);
		data[4] = (uint8_t)((int)(XYZ.roll/180.0f * 32768)%256);
		data[5] = (uint8_t)((int)(XYZ.pitch/180.0f * 32768)/256);
		data[6] = (uint8_t)((int)(XYZ.pitch/180.0f * 32768)%256);
		data[7] = (uint8_t)limit_max(wheel_num,127);
		data[8] = X_Data.Data[0];
		data[9] = X_Data.Data[1];
		data[10] = X_Data.Data[2];
		data[11] = X_Data.Data[3];
		data[12] = Y_Data.Data[0];
		data[13] = Y_Data.Data[1];
		data[14] = Y_Data.Data[2];
		data[15] = Y_Data.Data[3];
		data[16] = (uint8_t)(ADC_1/256);
		data[17] = (uint8_t)(ADC_1%256);
		data[18] = (uint8_t)(ADC_2/256);
		data[19] = (uint8_t)(ADC_2%256);

		Data_Concatenation(data, CONTR_DATA_LENGTH);
		DMAtest = HAL_UART_Transmit_DMA(&huart3, (uint8_t *)(&tx_data), sizeof(tx_data));
		
		send_Data(tx_data.data);
//		HAL_UART_Transmit_DMA(&huart3,Control_Data,NUM);		
//		Send_Vofa();
		vTaskDelayUntil(&xLastWakeTime, 60);
//		HAL_ADC_Stop_DMA(&hadc1);
	}
}

void send_Data(uint8_t *Receive)
{
	for(int i=0;i<7;i++){
		Data.key[6-i] = (int)(Receive[0] / pow(2,i+1)) % 2;
	}
	Data.Yaw = ((Receive[1]<<8) + Receive[2])/32768.0f * 180.0f;
	Data.Roll = ((Receive[3]<<8) + Receive[4])/32768.0f * 180.0f;
	Data.Pitch = ((Receive[5]<<8) + Receive[6])/32768.0f * 180.0f;
	Data.wheel = (int8_t)Receive[7];
	for(int i=0;i<4;i++){ Data.Xlenth.Datax[i] = Receive[8+i]; }
	for(int i=0;i<4;i++){ Data.Ylenth.Datay[i] = Receive[12+i]; }
}

void Send_Vofa(void)
{
//		HAL_UART_Transmit(&huart3,(uint8_t*)&XYZ.pitch,4,0xff);
//		HAL_UART_Transmit(&huart3,(uint8_t*)&XYZ.roll,4,0xff);
//		HAL_UART_Transmit(&huart3,(uint8_t*)&XYZ.yaw,4,0xff);
//		HAL_UART_Transmit(&huart3,(uint8_t*)&XYZ.pitch_speed,4,0xff);
//		HAL_UART_Transmit(&huart3,(uint8_t*)&XYZ.roll_speed,4,0xff);
//		HAL_UART_Transmit(&huart3,(uint8_t*)&XYZ.yaw_speed,4,0xff);
//		HAL_UART_Transmit(&huart3,(uint8_t*)&XYZ.Ax,4,0xff);
//		HAL_UART_Transmit(&huart3,(uint8_t*)&XYZ.Ay,4,0xff);
//		HAL_UART_Transmit(&huart3,(uint8_t*)&XYZ.Az,4,0xff);
//		HAL_UART_Transmit(&huart3,(uint8_t*)&send_rang1,4,0xff);
//		HAL_UART_Transmit(&huart3,(uint8_t*)&send_rang2,4,0xff);
//		HAL_UART_Transmit(&huart3,(uint8_t*)&end_rang1,4,0xff);
//		HAL_UART_Transmit(&huart3,(uint8_t*)&end_rang2,4,0xff);
//		HAL_UART_Transmit(&huart3,(uint8_t*)tail,4,0xff);
	
}

int limit_max(int num, int max)
{
	if(num > max){
		return max;
	}
	else if(num < -max){
		return -max;
	}
	return num;
}

/**
 * @brief ����ƴ�Ӻ�������֡ͷ�������롢���ݶΡ�֡βͷƴ�ӳ�һ������
 * @param data ���ݶε�����ָ��
 * @param data_lenth ���ݶγ���
 */
static void Data_Concatenation(uint8_t *data, uint16_t data_lenth)
{
    static uint8_t seq = 0;
    /// ֡ͷ����
    tx_data.frame_header.sof = 0xA5;                              // ����֡��ʼ�ֽڣ��̶�ֵΪ 0xA5
    tx_data.frame_header.data_length = data_lenth;                // ����֡�����ݶεĳ���
    tx_data.frame_header.seq = seq++;                             // �����
    Append_CRC8_Check_Sum((uint8_t *)(&tx_data.frame_header), 5); // ����֡ͷ CRC8 У��λ
    /// ������ID
    tx_data.cmd_id = CONTROLLER_CMD_ID;
    /// ���ݶ�
    memcpy(tx_data.data, data, data_lenth);
    /// ֡βCRC16������У��
    Append_CRC16_Check_Sum((uint8_t *)(&tx_data), DATA_FRAME_LENGTH);
}
