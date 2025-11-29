#include "kalman_filter.h"
#include <stdlib.h> // for NULL
#include <string.h> 

#define MAT_MUL(A, B, C) arm_mat_mult_f32(A, B, C)
#define MAT_ADD(A, B, C) arm_mat_add_f32(A, B, C)
#define MAT_SUB(A, B, C) arm_mat_sub_f32(A, B, C)
#define MAT_TRANS(A, B)  arm_mat_trans_f32(A, B)
#define MAT_INV(A, B)    arm_mat_inverse_f32(A, B)

void KF_Init_Matrix(arm_matrix_instance_f32 *mat, uint16_t rows, uint16_t cols, fp32 *data) {
    arm_mat_init_f32(mat, rows, cols, data);
}

// 注意：这个Init函数假设外部已经分配好了所有float数组的内存
// 这里只负责“连接”工作。实际分配在 main.c 中展示。
void KF_Init(KalmanFilter_t *kf, uint16_t x_dim, uint16_t z_dim) {
    kf->x_dim = x_dim;
    kf->z_dim = z_dim;
    // 具体的 arm_mat_init_f32 调用由用户在外部完成，或者在此处通过传入的大数组进行切分
    // 为了通用性，推荐用户在外部定义好 float 数组并自行调用 arm_mat_init_f32
    // 但为了方便，我们假设结构体内的矩阵已经在 main 中正确初始化了数据指针。
    
    // 初始化单位矩阵 I (Identity Matrix)
    // 假设 kf->I.pData 已经有了内存
    fp32 *pData = kf->I.pData;
    for(int i=0; i < x_dim * x_dim; i++) {
        pData[i] = 0.0f;
    }
    for(int i=0; i < x_dim; i++) {
        pData[i * x_dim + i] = 1.0f; // 对角线为1
    }
}

void KF_Predict(KalmanFilter_t *kf) {
    // 1. 状态预测: x_pred = F * x
    // 利用 temp_vector_x 暂存结果
    MAT_MUL(&kf->F, &kf->x, &kf->temp_vector_x); 
    // 将预测值拷贝回 x (或者直接交换指针，但拷贝更安全)
    memcpy(kf->x.pData, kf->temp_vector_x.pData, kf->x_dim * sizeof(fp32));

    // 2. 协方差预测: P_pred = F * P * F^T + Q
    // Step 2a: 计算 F * P -> temp_matrix_P
    MAT_MUL(&kf->F, &kf->P, &kf->temp_matrix_P);
    
    // Step 2b: 计算 F^T (转置)
    MAT_TRANS(&kf->F, &kf->temp_F_T);
    
    // Step 2c: temp_matrix_P * F^T -> P (暂时存回 P)
    // 注意：CMSIS 矩阵乘法结果不能是源操作数之一，所以必须用另一个 buffer
    // 这里我们借用 temp_matrix_P 作为中间存储有点危险，我们用 dedicated buffer 或者小心操作
    // 更稳妥的方式： A = F*P; B = A*F^T; P = B + Q
    
    // 我们使用 temp_matrix_P 存储 A (F*P)
    // 我们需要另一个 temp 来存储 B。这确实需要足够的内存。
    // 为了简化，我们假设 F_T 指向的内存足够大。
    
    // 正确的链式：
    // A (temp_matrix_P) = F * P
    // B (P) = A * F_T  <-- 注意：这里把结果直接写回 P 的内存是安全的，只要 P 不参与运算
    MAT_MUL(&kf->temp_matrix_P, &kf->temp_F_T, &kf->P);
    
    // Step 2d: P = P + Q
    MAT_ADD(&kf->P, &kf->Q, &kf->P);
}

void KF_Update(KalmanFilter_t *kf, fp32 *z_data) {
    // 创建一个临时的测量向量 wrapper，不需要复制数据
    arm_matrix_instance_f32 Z;
    arm_mat_init_f32(&Z, kf->z_dim, 1, z_data);

    // 1. 计算测量残差 y = z - H * x
    // H * x -> temp_vector_z (注意维度是 z_dim x 1)
    // 这里我们需要一个 z_dim 大小的 temp vector。复用 temp_z_x_dim。
    MAT_MUL(&kf->H, &kf->x, &kf->temp_z_x_dim); // Hx
    
    // y = z - Hx. 结果存入 Z (直接修改输入 z_data 在嵌入式里通常是允许的，或者用 temp)
    MAT_SUB(&Z, &kf->temp_z_x_dim, &Z); // 现在 Z 里面存的是 y (新息)

    // 2. 计算 S = H * P * H^T + R
    // A = P * H^T 
    MAT_TRANS(&kf->H, &kf->temp_H_T); // H^T
    MAT_MUL(&kf->P, &kf->temp_H_T, &kf->temp_K_denom); // P * H^T (存入 K_denom 暂存，维度 x_dim * z_dim)
    
    // B = H * A = H * P * H^T
    MAT_MUL(&kf->H, &kf->temp_K_denom, &kf->temp_S);
    
    // S = B + R
    MAT_ADD(&kf->temp_S, &kf->R, &kf->temp_S);

    // 3. 计算卡尔曼增益 K = P * H^T * S^-1
    // 我们已经计算了 numerator = P * H^T (在 temp_K_denom 中)
    // 计算 S^-1
    if (MAT_INV(&kf->temp_S, &kf->temp_S_inv) != ARM_MATH_SUCCESS) {
        // 矩阵奇异，求逆失败！通常直接返回，保持上一刻状态
        return; 
    }
    
    // K = numerator * S_inv
    MAT_MUL(&kf->temp_K_denom, &kf->temp_S_inv, &kf->K);

    // 4. 更新状态 x = x + K * y
    // K * y (y 存在 Z 中)
    MAT_MUL(&kf->K, &Z, &kf->temp_vector_x); // 结果是 x_dim x 1
    MAT_ADD(&kf->x, &kf->temp_vector_x, &kf->x);

    // 5. 更新协方差 P = (I - K * H) * P
    // I - K*H
    MAT_MUL(&kf->K, &kf->H, &kf->temp_matrix_P); // K*H (x_dim x x_dim)
    MAT_SUB(&kf->I, &kf->temp_matrix_P, &kf->temp_matrix_P); // I - KH
    
    // (I - KH) * P -> 存入 temp_F_T (借用内存)
    // 不能直接写回 P，因为 P 还在右边参与运算
    // 这里我们借用 temp_F_T 作为最终结果暂存区
    arm_matrix_instance_f32 *P_new = &kf->temp_F_T; // 只是为了别名方便
    
    MAT_MUL(&kf->temp_matrix_P, &kf->P, P_new);
    
    // 将 P_new 拷贝回 P
    memcpy(kf->P.pData, P_new->pData, kf->x_dim * kf->x_dim * sizeof(fp32));
}

void SimpleKF_Init(SimpleKF_Handle *hkf, uint16_t dim, SimpleKF_Config *cfg) {
    // 1. 调用底层的 Init (生成单位矩阵 I)
    KF_Init(&hkf->core, dim, dim); // 这里 z_dim = x_dim 因为 H 是单位矩阵

    // 2. 拷贝用户传入的配置数据到内部静态数组
    // 状态转移 F
    memcpy(hkf->core.F.pData, cfg->F_init, dim * dim * sizeof(fp32));
    // 过程噪声 Q
    memcpy(hkf->core.Q.pData, cfg->Q_init, dim * dim * sizeof(fp32));
    // 测量噪声 R
    memcpy(hkf->core.R.pData, cfg->R_init, dim * dim * sizeof(fp32));
    // 初始状态 X
    if(cfg->x_init != NULL) {
        memcpy(hkf->core.x.pData, cfg->x_init, dim * sizeof(fp32));
    }
    
    // 3. 设置 P (初始协方差)
    // 如果用户传了 P_init 数组，就用数组；否则设为简单的对角矩阵
    if (cfg->P_init != NULL) {
         memcpy(hkf->core.P.pData, cfg->P_init, dim * dim * sizeof(fp32));
    } else {
        // 默认为单位矩阵 * 1.0f
        memcpy(hkf->core.P.pData, hkf->core.I.pData, dim * dim * sizeof(fp32));
    }

    // 4. ***关键步骤***: 设置 H 为单位矩阵 (Identity)
    // 因为你的需求是 "H是单位矩阵"
    memcpy(hkf->core.H.pData, hkf->core.I.pData, dim * dim * sizeof(fp32));
}

fp32* SimpleKF_Run(SimpleKF_Handle *hkf, fp32 *meas_data) {
    // 1. 预测
    KF_Predict(&hkf->core);
    
    // 2. 更新 (传入观测数据)
    KF_Update(&hkf->core, meas_data);
    
    // 3. 返回最新状态的指针 (可以直接读取 x[0], x[1]...)
    return hkf->out_x;
}