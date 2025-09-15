#ifndef __POWER_CMD_TASK_H
#define __POWER_CMD_TASK_H

#define start_init_ar 0x100
#define control_ar 0x110
#define pos_cmd_ar 0x201

#include <pid.h>

typedef struct
{
	float start;
	float All;
	float lenth;
	float true_target;
	float true_now;
	PID_typedef outer;
	
}Move_cmd ;



void move_send_vofa(void);
void Move_init(void);
void X_pid(void);
void Y_pid(void);
void move_contril(void); //πÈ÷–
float limit_max_min(float num, float max, float min);
void free_move_control(void);
float quad_fun(float a, float b,float c, float x);




#endif

