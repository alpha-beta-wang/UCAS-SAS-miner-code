/**
 ********************************************************************************
 * Copyright (c) 2025 - ~, UCAS-SAS
 * @file kalman_filter.h
 * @author Asphr (zhuzhenyan23@mails.ucas.ac.cn)
 * @brief  （旧版本）卡尔曼滤波器c语言实现，多阶矩阵版本
 *      -# 如果您修改了此文件，请确保您的代码没有任何bug，更新版本号，写下您的名字和日期。
 * @date Nov 29, 2025
 * @version 1.0
 ********************************************************************************
 */
#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

#include "arm_math.h" // 这是 STM32 的数学库核心
#include "struct_typedef.h"

#ifdef __cplusplus
extern "C" {
#endif

// 定义卡尔曼滤波器结构体
typedef struct {
    // --- 核心矩阵 ---
    uint16_t x_dim; // 状态维度 (例如 2: 位置, 速度)
    uint16_t z_dim; // 测量维度 (例如 1: 位置)

    // 指向 CMSIS 矩阵实例的指针
    arm_matrix_instance_f32 x;    // 状态向量 (x_dim x 1)
    arm_matrix_instance_f32 P;    // 协方差矩阵 (x_dim x x_dim)
    arm_matrix_instance_f32 F;    // 状态转移矩阵 (x_dim x x_dim)
    arm_matrix_instance_f32 H;    // 测量矩阵 (z_dim x x_dim)
    arm_matrix_instance_f32 Q;    // 过程噪声 (x_dim x x_dim)
    arm_matrix_instance_f32 R;    // 测量噪声 (z_dim x z_dim)
    arm_matrix_instance_f32 K;    // 卡尔曼增益 (x_dim x z_dim)
    
    // --- 临时矩阵缓冲 (运算过程中的草稿纸) ---
    // 为了速度，我们牺牲一点内存，预先分配好中间变量，避免 malloc
    arm_matrix_instance_f32 temp_vector_x;  // 临时向量 (x_dim x 1)
    arm_matrix_instance_f32 temp_matrix_P;  // 临时矩阵 (x_dim x x_dim)
    arm_matrix_instance_f32 temp_F_T;       // F的转置
    arm_matrix_instance_f32 temp_H_T;       // H的转置
    arm_matrix_instance_f32 temp_z_x_dim;   // 用于计算 K * S_inv 等
    arm_matrix_instance_f32 temp_S;         // S = HPH' + R (z_dim x z_dim)
    arm_matrix_instance_f32 temp_S_inv;     // S的逆矩阵
    arm_matrix_instance_f32 temp_K_denom;   // 计算 K 的分母部分
    arm_matrix_instance_f32 I;              // 单位矩阵 Identity Matrix

} KalmanFilter_t;

/**
 * @brief 初始化滤波器
 * @param kf 滤波器结构体指针
 * @param x_dim 状态维度
 * @param z_dim 测量维度
 */
void KF_Init(KalmanFilter_t *kf, uint16_t x_dim, uint16_t z_dim);

/**
 * @brief 预测步骤 (Predict)
 * x = F*x
 * P = F*P*F' + Q
 */
void KF_Predict(KalmanFilter_t *kf);

/**
 * @brief 更新步骤 (Update)
 * K = P*H' * inv(H*P*H' + R)
 * x = x + K*(z - H*x)
 * P = (I - K*H) * P
 * @param z_data 测量数据数组指针
 */
void KF_Update(KalmanFilter_t *kf, fp32 *z_data);

// --- 用户使用的句柄 ---
typedef struct {
    KalmanFilter_t core;      // 包含之前的底层核心结构体
    fp32 *out_x;       // 输出状态指针
} SimpleKF_Handle;

// --- 初始化配置结构体 ---
typedef struct {
    fp32 *F_init; // 初始状态转移矩阵数据
    fp32 *Q_init; // 过程噪声数据
    fp32 *R_init; // 测量噪声数据
    fp32 *P_init; // 初始协方差 (对角线值, 比如 1.0)
    fp32 *x_init; // 初始状态
} SimpleKF_Config;

// --- 核心函数 ---
void SimpleKF_Init(SimpleKF_Handle *hkf, uint16_t dim, SimpleKF_Config *cfg);
fp32* SimpleKF_Run(SimpleKF_Handle *hkf, fp32 *meas_data);


// --- 魔法宏：一行代码定义所有静态内存 ---
// NAME: 你的滤波器名字 (例如: my_tracker)
// DIM:  状态维度 (例如: 2)。这里假设 H=I，所以测量维度也是 DIM
#define DEFINE_SIMPLE_KF(NAME, DIM) \
    static fp32 NAME##_x[DIM]; \
    static fp32 NAME##_P[DIM * DIM]; \
    static fp32 NAME##_F[DIM * DIM]; \
    static fp32 NAME##_H[DIM * DIM]; \
    static fp32 NAME##_Q[DIM * DIM]; \
    static fp32 NAME##_R[DIM * DIM]; \
    static fp32 NAME##_K[DIM * DIM]; \
    static fp32 NAME##_I[DIM * DIM]; \
    static fp32 NAME##_temp_vx[DIM]; \
    static fp32 NAME##_temp_mP[DIM * DIM]; \
    static fp32 NAME##_temp_FT[DIM * DIM]; \
    static fp32 NAME##_temp_HT[DIM * DIM]; \
    static fp32 NAME##_temp_zx[DIM * DIM]; \
    static fp32 NAME##_temp_S[DIM * DIM]; \
    static fp32 NAME##_temp_Sinv[DIM * DIM]; \
    static fp32 NAME##_temp_Kden[DIM * DIM]; \
    SimpleKF_Handle NAME = { \
        .core = { \
            .x = {DIM, 1, NAME##_x}, \
            .P = {DIM, DIM, NAME##_P}, \
            .F = {DIM, DIM, NAME##_F}, \
            .H = {DIM, DIM, NAME##_H}, \
            .Q = {DIM, DIM, NAME##_Q}, \
            .R = {DIM, DIM, NAME##_R}, \
            .K = {DIM, DIM, NAME##_K}, \
            .I = {DIM, DIM, NAME##_I}, \
            .temp_vector_x = {DIM, 1, NAME##_temp_vx}, \
            .temp_matrix_P = {DIM, DIM, NAME##_temp_mP}, \
            .temp_F_T = {DIM, DIM, NAME##_temp_FT}, \
            .temp_H_T = {DIM, DIM, NAME##_temp_HT}, \
            .temp_z_x_dim = {DIM, 1, NAME##_temp_zx}, \
            .temp_S = {DIM, DIM, NAME##_temp_S}, \
            .temp_S_inv = {DIM, DIM, NAME##_temp_Sinv}, \
            .temp_K_denom = {DIM, DIM, NAME##_temp_Kden} \
        }, \
        .out_x = NAME##_x \
    };

#ifdef __cplusplus
}
#endif

#endif
