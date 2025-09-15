#include "Neure_adaption.h"
#include <main.h>

	
Neure_ang_spd_pid ang_spd_pid;
Neure_pid PID_tset;

void Neure_ang_spd_init(Neure_ang_spd_pid * PID, float angle_error_w, float speed_w, float angle_error_n, float speed_n, float first_K, float first_w_add,
	float speed_error_w, float angle_w, float speed_error_n, float angle_n, float scrond_K, float scrond_w_add, float max_output, float max_speed)
{
	PID->angle_error_w = angle_error_w;               
	PID->speed_w = speed_w;
	PID->angle_error_n = angle_error_n;                
	PID->speed_n = speed_n;	
	PID->first_K = first_K;
	PID->first_w_add = first_w_add;
	PID->speed_error_w = speed_error_w;
	PID->angle_w = angle_w;
	PID->speed_error_n = speed_error_n;
	PID->angle_n = angle_n;	
	PID->scrond_K = scrond_K;
	PID->scrond_w_add = scrond_w_add;
	PID->max_output = max_output;
	PID->max_speed = max_speed;
	PID->speed_target = 0;
	PID->u_out = 0;
	PID->output = 0;
}

void Neure_init(Neure_pid * PID, float wp, float wi, float wd, float K, float Np, float Ni, float Nd, float max_out, float I_out)
{
	//输出速率
	PID->K = K;
	//学习速率
	PID->n[0] = Np;
	PID->n[1] = Ni;
	PID->n[2] = Nd;
	//权重速率
	PID->w[0] = wp;
	PID->w[1] = wi;
	PID->w[2] = wd;
	PID->max_out = max_out;	
	PID->max_I_out = I_out;
}

float Neure_pid_cal(Neure_pid * PID, float measure, float target)    //增量式
{
	if(PID == NULL)
		return 0;
	
	PID->error[2] = PID->error[1];																							//误差值传递，1为上一次，2为上上次
	PID->error[1] = PID->error[0];																							//误差值传递，0为最新误差，1为上一次
	PID->measure = measure;																											//参数传递，下同
	PID->target = target;
	PID->error[0] =target - measure;
	
	if(PID->error[0]>4096)	PID->error[0]=PID->error[0]-8191;							//角度环误差处理，限制在-4096 ~~ +4096
	else if(PID->error[0]<-4096)	PID->error[0]=PID->error[0]+8191;
	
	PID->x[0] = PID->error[0] - PID->error[1];                                                                              //输入参数更新
	PID->x[1] = PID->error[0];
	PID->x[2] = PID->error[0] - 2 * PID->error[1] + PID->error[2];
	
	PID->w[0] = PID->w[0] + PID->n[0] * PID->error[0] * PID->x[0] * PID->u_out;                                             //权重比更新
	PID->w[1] = PID->w[1] + PID->n[1] * PID->error[0] * PID->x[1] * PID->u_out;
	PID->w[2] = PID->w[2] + PID->n[2] * PID->error[0] * PID->x[2] * PID->u_out;
	PID->w[3] = abs_num(PID->w[0]) + abs_num(PID->w[1]) + abs_num(PID->w[2]);
	
	PID->w[0] = PID->w[0] / PID->w[3];                                                                                      //权重归1化处理
	PID->w[1] = PID->w[1] / PID->w[3];
	PID->w[2] = PID->w[2] / PID->w[3];
	
	PID->P_out = PID->w[0] * PID->x[0];                                                                                      //PID输出计算
	PID->I_out = PID->w[1] * PID->x[1];
	PID->I_out = limitmax(PID->I_out, PID->max_I_out);
	PID->D_out = PID->w[2] * PID->x[2];
	
	PID->u_out = PID->u_out + PID->K * (PID->P_out + PID->I_out + PID->D_out);
	PID->OUT = limitmax(PID->u_out, PID->max_out);
	
	return PID->OUT;
}

float Neure_pid_angle_speed_cal(Neure_ang_spd_pid * PID, float measure, float target, float speed)
{
	if(PID == NULL)
		return 0;
	//传递参数
	PID->measure = measure;
	PID->target = target;
	PID->speed = speed;
	PID->angle_error = target - measure;
	
	if(PID->angle_error>4096)	PID->angle_error=PID->angle_error-8191;							//角度环误差处理，限制在-4096 ~~ +4096
	else if(PID->angle_error<-4096)	PID->angle_error=PID->angle_error+8191;
	//第一层 位置层 权重 更新
	PID->angle_error_w = PID->angle_error_w + abs_num(PID->angle_error_n * PID->angle_error * (PID->speed_target - PID->speed) * PID->s_out);
	PID->speed_w = PID->speed_w - abs_num(PID->speed_n * (PID->speed_target - PID->speed) * PID->s_out);
	PID->first_add = abs_num(PID->angle_error_w) + abs_num(PID->speed_w);                        //权重归1化处理
	PID->angle_error_w = PID->angle_error_w/PID->first_add * PID->first_w_add;
	PID->speed_w = PID->speed_w/PID->first_add * PID->first_w_add;
	//第一层 位置层 输出计算 
	PID->s_out = PID->first_K * (PID->angle_error * PID->angle_error_w + PID->speed * PID->speed_w);
	PID->speed_target = limitmax(PID->s_out, PID->max_speed);
	//第一层 输出作为参数传入第二层 速度层
	PID->speed_error = PID->speed_target - PID->speed;
	//第二层 权重更新
	PID->speed_error_w = PID->speed_error_w + abs_num(PID->speed_error_n * PID->speed_error * PID->angle_error * PID->u_out);
	PID->angle_w = PID->angle_w + abs_num(PID->angle_n * PID->angle_error * PID->angle_error * PID->u_out);
	PID->scrond_add = abs_num(PID->speed_error_w) + abs_num(PID->angle_w);                        //权重归1化处理
	PID->speed_error_w = PID->speed_error_w/PID->scrond_add * PID->scrond_w_add;
	PID->angle_w = PID->angle_w/PID->scrond_add * PID->scrond_w_add;
	//计算总输出
	PID->u_out = PID->scrond_K * (PID->speed_error_w * PID->speed_error + PID->angle_w * PID->angle_error);
	PID->output = limitmax(PID->u_out, PID->max_output);
	
	return PID->output;
	
}

void Neure_pid_init(void)
{
	Neure_init(&PID_tset, 0.1, 0.1, 0.1, 0.01, 0.4, 0.35, 0.4, 16384, 200);
	Neure_ang_spd_init(&ang_spd_pid, 0.1, 0.1, 1, 700, 0.08, 150, 0.1, 0.1, 20, 0.5, 0.8, 100, 30000, 1000);
	
	
}

float abs_num(float num)
{
	if(num < 0)
	{
		return -num;
	}
	return num;
}

float limitmax(float input, float max)
{
	if (input > max)       
        {                      
            input = max;       
        }                      
        else if (input < -max) 
        {                      
            input = -max;      
        } 
	return input;
}








