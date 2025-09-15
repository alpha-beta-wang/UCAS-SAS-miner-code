#ifndef __NEURE_ADAPTION_H
#define __NEURE_ADAPTION_H





typedef struct
{
	
	//输入层参数
	float measure; //测量值
	float target;  //目标值
	
	float x[3];    //输入参数
	float w[4];    //输入权重
	
	float K;       //比例系数 累加速率
	float n[3];       //学习速率
	
	float error[3];
	float P_out;
	float I_out;
	float D_out;
	float u_out;   //输出控制律
	float OUT;     
	float max_out;
	float max_I_out;
	
}Neure_pid;

typedef struct
{
	
	//输入层参数
	float measure; //测量值
	float target;  //目标值
	
	//第一层
	float angle_error;
	float speed;
	
	float angle_error_w;                //权重
	float speed_w;
	float angle_error_n;                //学习速率
	float speed_n;
	float first_add;
	float first_w_add;
	
	float first_K;                      //第一层比例系数
	float s_out;
	float speed_target;                 //第一层输出
	
	//第二层
	float speed_error;
	
	float speed_error_w;
	float angle_w;
	float speed_error_n;
	float angle_n;
	float scrond_add;
	float scrond_w_add;
	
	float scrond_K;
	float u_out;
	float output;
	float max_output;
	float max_speed;
	
}Neure_ang_spd_pid;

float abs_num(float num);
float limitmax(float input, float max);
void Neure_pid_init(void);
float Neure_pid_cal(Neure_pid * PID, float measure, float target);
void Neure_ang_spd_init(Neure_ang_spd_pid * PID, float angle_error_w, float speed_w, float angle_error_n, float speed_n, float first_K, float first_w_add,
	float speed_error_w, float angle_w, float speed_error_n, float angle_n, float scrond_K, float scrond_w_add, float max_output, float max_speed);

float Neure_pid_angle_speed_cal(Neure_ang_spd_pid * PID, float measure, float target, float speed);

#endif



