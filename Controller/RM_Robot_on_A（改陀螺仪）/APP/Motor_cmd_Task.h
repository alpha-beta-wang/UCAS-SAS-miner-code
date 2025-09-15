#ifndef __MOTOR_CMD_TASK_H
#define __MOTOR_CMD_TASK_H

#include <main.h>
#define MOTOR_SPEED_MAX 5000

#define FRAME_HEADER_LENGTH 5 // 帧头数据长度
#define CMD_ID_LENGTH 2       // 命令码ID数据长度
#define CONTR_DATA_LENGTH 30        // 数据段长度
#define FRAME_TAIL_LENGTH 2   // 帧尾数据长度

#define DATA_FRAME_LENGTH 39 // 整个数据帧的长度

#define CONTROLLER_CMD_ID 0x0302 // 自定义控制器命令码

typedef __packed struct
{
    __packed struct
    {
        uint8_t sof;              // 起始字节，固定值为0xA5
        uint16_t data_length;     // 数据帧中data的长度
        uint8_t seq;              // 包序号
        uint8_t crc8;             // 帧头CRC8校验
    } frame_header;               // 帧头
    __packed uint16_t cmd_id;     // 命令码
    __packed uint8_t data[30];    // 自定义控制器的数据帧
    __packed uint16_t frame_tail; // 帧尾CRC16校验
} Controller_t;                   // 自定义控制器数据包


void Send_Vofa(void);
int limit_max(int num, int max);

typedef struct air_ring
{
	uint8_t key[7];
	float Yaw;
	float Roll;
	float Pitch;
	int wheel;
	union{
		uint8_t Datax[4];
		float X_Lenth_Data;
	}Xlenth;
	
	union{
		uint8_t Datay[4];
		float Y_Lenth_Data;
	}Ylenth;
	
}Receive_Data;



void send_Data(uint8_t *Receive);
void show_moveit(void);
void move_init(void);
void Arrows_UP(unsigned int color);
void Arrows_Down(unsigned int color);
void Arrows_Left(unsigned int color); 
void Arrows_Right(unsigned int color);
void move_arrows(void);
void Arrows_Right_Up(unsigned int color);
void Arrows_Right_Down(unsigned int color);
void Arrows_Left_Up(unsigned int color);
void Arrows_Left_Down(unsigned int color);
void show_gyro_move(void);
void show_gyro_move_line(unsigned int color);




#endif
















