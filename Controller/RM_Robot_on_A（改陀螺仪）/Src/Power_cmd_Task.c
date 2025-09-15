#include "Power_cmd_Task.h"
#include "Motor_cmd_Task.h"
#include "cmsis_os.h"
#include "bsp_can.h"
#include "pid.h"
#include "usart.h"

Move_cmd X,Y;

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
extern PID_typedef 			Motor_pid[14];
extern Motor_measure_t  Motor_measure[14];



extern unsigned char tail[4];
int cmd_mode=0;

void Power_cmd_task(void const * argument)
{
  for(;;)
  {
	  
//	  move_send_vofa();
	  
	  switch(cmd_mode)
	  {
		  case start_init_ar:
			  Move_init();
			  break;
		  case control_ar:
			  move_contril();			  
			  break;
		  case pos_cmd_ar:
			  free_move_control();
			  break;
		  
	  }
	   
    osDelay(10);
  }
}

void free_move_control(void) //自由控制
{
	X.true_now = (Motor_measure[0].total_angle - X.start) / X.All * X.lenth;
	Y.true_now = (Motor_measure[1].total_angle - Y.start) / Y.All * Y.lenth;
	
	if(Motor_measure[0].speed > 50){
		Motor_pid[0].Kp = 10;
		Motor_pid[0].Kd = 0;
		Motor_pid[0].Temp_target = Motor_measure[0].speed + 25;
	}
	else if(Motor_measure[0].speed < -50){
		Motor_pid[0].Kp = 10;
		Motor_pid[0].Kd = 0;
		Motor_pid[0].Temp_target = Motor_measure[0].speed - 25;
	}
	else{
		Motor_pid[0].Kp = 0;
		Motor_pid[0].Kd = 30;
		Motor_pid[0].Temp_target = 0;
	}	
	PID_Init(&Motor_pid[0],PID_POSITION_SPEED ,Motor_pid[0].Kp,Motor_pid[0].Ki,Motor_pid[0].Kd,Motor_pid[0].Max_iout,Motor_pid[0].Max_out,0);
	
	if(Motor_measure[1].speed > 50){
		Motor_pid[1].Temp_target = Motor_measure[1].speed + 35;
	}
	else if(Motor_measure[1].speed < -50){
		Motor_pid[1].Temp_target = Motor_measure[1].speed - 35;
	}
	else{
		Motor_pid[1].Temp_target = Motor_measure[1].speed;
	}
	PID_Init(&Motor_pid[1],PID_POSITION_SPEED ,Motor_pid[1].Kp,Motor_pid[1].Ki,0,Motor_pid[1].Max_iout,Motor_pid[1].Max_out,0);
	
//	X_pid();
//	Y_pid();
}

float quad_fun(float a, float b,float c, float x)
{
	float y;
	y = a*x*x + b*x + c;
	return y;
}

void move_contril(void) //归中
{
	X.outer.Kp = 500;
	X.outer.Max_out = 4000;
	X.true_target = 120;
	Y.outer.Kp = 500;
	Y.outer.Max_out = 4000;
	Y.true_target = 150;
	
	if((X.true_now < 121.0f) && (X.true_now > 119.0f)){
		if((Y.true_now < 151.0f) && (Y.true_now > 149.0f)){
			cmd_mode = pos_cmd_ar;
		}
	}
	
	X_pid();
	Y_pid();
}

void X_pid(void)
{
	X.true_now = (Motor_measure[0].total_angle - X.start) / X.All * X.lenth;
	PID_Init(&X.outer,PID_POSITION_SPEED ,X.outer.Kp,X.outer.Ki,X.outer.Kd,X.outer.Max_iout,X.outer.Max_out,0);
	Motor_pid[0].Temp_target = PID_calc2(&X.outer, X.true_now, limit_max_min(X.true_target,X.lenth,0), (float)Motor_measure[0].speed);
	PID_Init(&Motor_pid[0],PID_POSITION_SPEED ,Motor_pid[0].Kp,Motor_pid[0].Ki,0,Motor_pid[0].Max_iout,Motor_pid[0].Max_out,0);
}

void Y_pid(void)
{
	Y.true_now = (Motor_measure[1].total_angle - Y.start) / Y.All * Y.lenth;
	PID_Init(&Y.outer,PID_POSITION_SPEED ,Y.outer.Kp,Y.outer.Ki,Y.outer.Kd,Y.outer.Max_iout,Y.outer.Max_out,0);
	Motor_pid[1].Temp_target = PID_calc2(&Y.outer, Y.true_now, limit_max_min(Y.true_target,Y.lenth,0), (float)Motor_measure[1].speed);
	PID_Init(&Motor_pid[1],PID_POSITION_SPEED ,Motor_pid[1].Kp,Motor_pid[1].Ki,0,Motor_pid[1].Max_iout,Motor_pid[1].Max_out,0);
}

void Move_init(void)
{
	static int num[2]={0};
		
	if(Motor_measure[0].torque_current < -5000){
		num[0]++;
	}
	if(Motor_measure[1].torque_current < -5000){
		num[1]++;
	}
	
	if(num[0] > 3){
		Motor_pid[0].Temp_target = 0;
	}
	else{
		Motor_pid[0].Temp_target = -1000;
	}
	if(num[1] > 3){
		Motor_pid[1].Temp_target = 0;
	}
	else{
		Motor_pid[1].Temp_target = -1000;
	}
	
	if( (num[0] > 3) && (num[1] > 3) ){
		osDelay(100);
		Motor_measure[0].round_cnt = 0;
		Motor_measure[1].round_cnt = 0;
		osDelay(1);
		X.start = Motor_measure[0].total_angle;
		X.lenth = 240.0f;
		X.All = 579013.0f;
		Y.start = Motor_measure[1].total_angle;
		Y.lenth = 300.0f;
		Y.All = 690152.0f;
		osDelay(1);
		
		cmd_mode = control_ar;
	}
	
}


void move_send_vofa(void)
{
//	static float Data_Buff[10]={0};
	
//	Data_Buff[0] = Motor_measure[0].torque_current;
//	Data_Buff[1] = Motor_measure[1].torque_current;
//	Data_Buff[2] = Motor_measure[0].speed;
//	Data_Buff[3] = Motor_measure[1].speed;
//	Data_Buff[4] = Motor_pid[0].Temp_target;
//	Data_Buff[5] = Motor_pid[1].Temp_target;
	
	
//	HAL_UART_Transmit(&huart3,(uint8_t*)&Data_Buff[0],4,0xff);
//	HAL_UART_Transmit(&huart3,(uint8_t*)&Data_Buff[1],4,0xff);
//	HAL_UART_Transmit(&huart3,(uint8_t*)&Data_Buff[2],4,0xff);
//	HAL_UART_Transmit(&huart3,(uint8_t*)&Data_Buff[3],4,0xff);
//	HAL_UART_Transmit(&huart3,(uint8_t*)&Data_Buff[4],4,0xff);
//	HAL_UART_Transmit(&huart3,(uint8_t*)&Data_Buff[5],4,0xff);
//	HAL_UART_Transmit(&huart3,(uint8_t*)tail,4,0xff);
	
}


float limit_max_min(float num, float max, float min)
{
	float output;
	if(num > max){
		output = max;
	}
	else if(num < min){
		output = min;
	}
	else{
		output = num;
	}
	
	return output;	
}

