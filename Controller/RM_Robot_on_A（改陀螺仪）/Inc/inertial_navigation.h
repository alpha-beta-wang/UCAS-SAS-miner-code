#ifndef __INERTIAL_NAVIGATION_H
#define __INERTIAL_NAVIGATION_H


//// 定义陀螺仪的欧拉角数据结构
//typedef struct {
//    double pitch;  // 俯仰角
//    double roll;   // 横滚角
//    double yaw;    // 偏航角
//} Gyroscope;

//// 定义陀螺仪的欧拉角速度数据结构
//typedef struct {
//    double pitchVel;  // 俯仰角速度
//    double rollVel;   // 横滚角速度
//    double yawVel;    // 偏航角速度
//} AngularVelocity;

//// 定义加速度计的数据结构
//typedef struct {
//    double x;  // X轴加速度
//    double y;  // Y轴加速度
//    double z;  // Z轴加速度
//} Accelerometer;

// 定义位置和速度的数据结构
typedef struct {
    double x;  // X轴位置
    double y;  // Y轴位置
    double z;  // Z轴位置
    double vx; // X轴速度
    double vy; // Y轴速度
    double vz; // Z轴速度
} State;
void estimateState(void);
void state_init(void);

#endif


