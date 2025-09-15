#include "inertial_navigation.h"
#include "bsp_can.h"
#include <stdio.h>
#include <math.h>

#define PI 3.14159265
extern Gyro_measure_t XYZ; 
State state;
double pitch = 0;
double roll = 0;
double yaw = 0;
double accelRotX = 0;
double accelRotY = 0;
double accelRotZ = 0;
double mat[3][3];
// 利用陀螺仪的欧拉角和角速度以及加速度计数据进行状态估计
void estimateState(void) { //10ms
//        // 更新姿态

        // 计算旋转矩阵
	pitch = XYZ.pitch * (PI / 180); //角度转弧度 
	roll = XYZ.roll * (PI / 180);
	yaw = XYZ.yaw * (PI / 180);
    mat[0][0] = cos(yaw) * cos(roll) - sin(pitch) * sin(yaw) * sin(roll);
    mat[0][1] = cos(roll) * sin(yaw) + cos(yaw) * sin(pitch) * sin(roll);
    mat[0][2] = -cos(pitch) * sin(roll);
    mat[1][0] = -cos(pitch) * sin(yaw);
    mat[1][1] = cos(pitch) * cos(yaw);
    mat[1][2] = sin(pitch);
    mat[2][0] = cos(yaw) * sin(pitch) * sin(roll) + cos(roll) * sin(yaw);
    mat[2][1] = sin(yaw) * sin(pitch) * sin(roll) - cos(yaw) * cos(roll);
    mat[2][2] = cos(pitch) * cos(roll);
	
	

        // 旋转加速度
//    accelRotX = (XYZ.Ax - XYZ.Ax_last) * mat[0][0] + (XYZ.Ay - XYZ.Ay_last) * mat[1][0] + (XYZ.Az - XYZ.Az_last) * mat[2][0];
//    accelRotY = (XYZ.Ax - XYZ.Ax_last) * mat[0][1] + (XYZ.Ay - XYZ.Ay_last) * mat[1][1] + (XYZ.Az - XYZ.Az_last) * mat[2][1];
//    accelRotZ = (XYZ.Ax - XYZ.Ax_last) * mat[0][2] + (XYZ.Ay - XYZ.Ay_last) * mat[1][2] + (XYZ.Az - XYZ.Az_last) * mat[2][2];
	  accelRotX = XYZ.roll_speed * mat[0][0] + XYZ.pitch_speed * mat[1][0] + XYZ.yaw_speed * mat[2][0];
      accelRotY = XYZ.roll_speed * mat[0][1] + XYZ.pitch_speed * mat[1][1] + XYZ.yaw_speed * mat[2][1];
      accelRotZ = XYZ.roll_speed  * mat[0][2] + XYZ.pitch_speed * mat[1][2] + XYZ.yaw_speed * mat[2][2];

        // 更新速度
    state.vx += (accelRotX * 0.01);
    state.vy += (accelRotY * 0.01);
    state.vz += (accelRotZ * 0.01);
          
        // 更新位置
    state.x += (state.vx * 0.01);
    state.y += (state.vy * 0.01);
    state.z += (state.vz * 0.01);
	
	// 更新重力加速度
	XYZ.Ax_last = XYZ.Ax;
	XYZ.Ay_last = XYZ.Ay;
	XYZ.Az_last = XYZ.Az;

}


void state_init(void)
{
	state.x = 0.0;
    state.y = 0.0;
    state.z = 0.0;
    state.vx = 0.0;
    state.vy = 0.0;
    state.vz = 0.0;
}




