#include "Filter.h"
#include "filter.h"
#include "string.h"
#include "pid.h"
#include <math.h>
#include <stdbool.h>

#define SAFE_DIV(a, b)    ((fabs(b) < 1e-6f) ? 0.0f : (a / b))  // ????
#define LIMIT_VAL(x, min, max) ((x) < (min) ? (min) : ((x) > (max) ? (max) : (x))) // ????

void Kalman_Init(KF_t *kf, float dt) {
    kf->x[0] = 0.0f; kf->x[1] = 0.0f;
    kf->P[0][0] = 1.0f; kf->P[1][1] = 1.0f;
    kf->F[0][0] = 1.0f; kf->F[0][1] = dt;
    kf->F[1][0] = 0.0f; kf->F[1][1] = 1.0f;
    kf->B[0] = 0.5f * dt * dt; kf->B[1] = dt;
    kf->Q[0][0] = 0.001f; kf->Q[1][1] = 0.001f;
    kf->R[0][0] = 0.01f; kf->R[1][1] = 0.001f;
    kf->is_error = false;
}

/**
 * @brief 云台姿态卡尔曼预测 (包含超前预测逻辑)
 * @param kf: 云台卡尔曼结构体指针
 * @param u: 控制输入 (可以是摇杆速度，辅助预测)
 * @param dt: 采样时间
 * @param predict_steps: 超前预测步数 (例如 1~5)
 * @return 超前预测的角度 θ_pred
 */
float AttitudeKF_PredictAhead(KF_t *kf,GimbalDataFrame *gimbal_data ,float u, float dt, int predict_steps) {
    kf->x[0] = gimbal_data->meas_pos; // 云台角度
    kf->x[1] = gimbal_data->meas_vel; // 云台角速度
    // 1. 先进行当前时刻的常规预测
    float x0_pred = kf->F[0][0] * kf->x[0] + kf->F[0][1] * kf->x[1] + kf->B[0] * u;
    float x1_pred = kf->F[1][0] * kf->x[0] + kf->F[1][1] * kf->x[1] + kf->B[1] * u;
    
    // 2. 循环迭代进行超前预测 (假设模型不变，利用当前速度推演未来)
    float theta_pred = x0_pred;
    float omega_pred = x1_pred;
    
    for(int i = 0; i < predict_steps; i++) {
        theta_pred += omega_pred * dt; // 假设匀速预测 (或加入加速度模型)
        // omega_pred 保持不变，或根据摇杆趋势微调
    }

    // --------------------------
    // 2. 协方差预测: P_pred = F * P_prev * F^T + Q
    // --------------------------
    // 先计算 F * P_prev (中间矩阵 temp_P)
    float temp_P00 = kf->F[0][0] * kf->P[0][0] + kf->F[0][1] * kf->P[1][0];
    float temp_P01 = kf->F[0][0] * kf->P[0][1] + kf->F[0][1] * kf->P[1][1];
    float temp_P10 = kf->F[1][0] * kf->P[0][0] + kf->F[1][1] * kf->P[1][0];
    float temp_P11 = kf->F[1][0] * kf->P[0][1] + kf->F[1][1] * kf->P[1][1];

    // 再计算 temp_P * F^T (F的转置)，并加上过程噪声 Q
    float F_T[2][2] = {{kf->F[0][0], kf->F[1][0]}, 
                        {kf->F[0][1], kf->F[1][1]}}; // F的转置矩阵

    kf->P[0][0] = temp_P00 * F_T[0][0] + temp_P01 * F_T[1][0] + kf->Q[0][0];
    kf->P[0][1] = temp_P00 * F_T[0][1] + temp_P01 * F_T[1][1] + kf->Q[0][1];
    kf->P[1][0] = temp_P10 * F_T[0][0] + temp_P11 * F_T[1][0] + kf->Q[1][0];
    kf->P[1][1] = temp_P10 * F_T[0][1] + temp_P11 * F_T[1][1] + kf->Q[1][1];
    
    kf->x[0] = x0_pred;
    kf->x[1] = x1_pred;
    
    if (isnan(theta_pred) == true) {
        kf->is_error = true;
        Kalman_Init(kf, dt); // 重新初始化卡尔曼滤波器
        return 0.0f; // 返回一个安全值
    }
    return theta_pred; // 返回超前预测的角度
}

/**
 * @brief 电机状态卡尔曼更新
 * @param kf: 电机卡尔曼结构体指针
 * @param u: 控制输入 (即当前发送给电机的电流，用于模型预测)
 * @param z: 测量值 [编码器角度, 编码器速度]
 * @param dt: 采样时间
 */
void MotorKF_Update(KF_t *kf, float u, float z[2], float dt) {
    // --- 预测步 ---
    float x0_pred = kf->F[0][0] * kf->x[0] + kf->F[0][1] * kf->x[1] + kf->B[0] * u;
    float x1_pred = kf->F[1][0] * kf->x[0] + kf->F[1][1] * kf->x[1] + kf->B[1] * u;
    
    // (协方差 P 预测矩阵运算略)
    
    // --- 更新步 ---
    // 计算残差 y = z - H*x_pred (H为单位阵)
    float y0 = z[0] - x0_pred;
    float y1 = z[1] - x1_pred;

    // 观测矩阵 H (单位矩阵，因为直接观测角度和角速度)
    float H[2][2] = {{1.0f, 0.0f}, 
                      {0.0f, 1.0f}};


    // --------------------------
    // 2. 计算创新协方差: S = H * P_pred * H^T + R
    //    (H是单位阵，故 H*P*H^T = P)
    // --------------------------
    float S00 = kf->P[0][0] + kf->R[0][0];
    float S01 = kf->P[0][1] + kf->R[0][1];
    float S10 = kf->P[1][0] + kf->R[1][0];
    float S11 = kf->P[1][1] + kf->R[1][1];

    // --------------------------
    // 3. 计算 S 的逆矩阵 (2x2矩阵求逆公式)
    //    逆矩阵公式: inv(S) = (1/det) * [[S11, -S01], [-S10, S00]]
    // --------------------------
    float det = S00 * S11 - S01 * S10; // 行列式
    if (fabs(det) < 1e-6f) {
        det = 1e-6f; // 防止行列式为0
    }
    float inv_det = 1.0f / det;

    float S_inv00 =  S11 * inv_det;
    float S_inv01 = -S01 * inv_det;
    float S_inv10 = -S10 * inv_det;
    float S_inv11 =  S00 * inv_det;

    // --------------------------
    // 4. 计算卡尔曼增益: K = P_pred * H^T * S_inv
    //    (H是单位阵，故 H^T 也是单位阵)
    // --------------------------
    float K00 = kf->P[0][0] * S_inv00 + kf->P[0][1] * S_inv10;
    float K01 = kf->P[0][0] * S_inv01 + kf->P[0][1] * S_inv11;
    float K10 = kf->P[1][0] * S_inv00 + kf->P[1][1] * S_inv10;
    float K11 = kf->P[1][0] * S_inv01 + kf->P[1][1] * S_inv11;

    // --------------------------
    // 5. 状态更新: x_est = x_pred + K * y
    // --------------------------
    // 状态更新
    kf->x[0] = x0_pred + K00 * y0 + K01 * y1; // 滤波后的电机角度
    kf->x[1] = x1_pred + K10 * y0 + K11 * y1; // 滤波后的电机速度

    // --------------------------
    // 6. 协方差更新: P_est = (I - K * H) * P_pred
    // --------------------------
    float I_KH00 = 1.0f - K00;
    float I_KH01 = -K01;
    float I_KH10 = -K10;
    float I_KH11 = 1.0f - K11;

    // 计算 (I - K*H) * P_pred
    float P00 = I_KH00 * kf->P[0][0] + I_KH01 * kf->P[1][0];
    float P01 = I_KH00 * kf->P[0][1] + I_KH01 * kf->P[1][1];
    float P10 = I_KH10 * kf->P[0][0] + I_KH11 * kf->P[1][0];
    float P11 = I_KH10 * kf->P[0][1] + I_KH11 * kf->P[1][1];

    // 更新协方差矩阵
    kf->P[0][0] = P00;
    kf->P[0][1] = P01;
    kf->P[1][0] = P10;
    kf->P[1][1] = P11;
}



// // 初始化缓存
// void HistoryBuffer_Init(GimbalHistoryBuffer *buf) {
//     buf->index = 0;
//     buf->count = 0;
//     for (int i=0; i<HISTORY_LEN; i++) {
//         buf->data[i].joy_target_vel = 0.0f;
//         buf->data[i].meas_pos = 0.0f;
//         buf->data[i].meas_vel = 0.0f;
//     }
// }

// // 写入一帧新数据到缓存
// void HistoryBuffer_Write(GimbalHistoryBuffer *buf, GimbalDataFrame frame) {
//     buf->data[buf->index] = frame;
//     buf->index = (buf->index + 1) % HISTORY_LEN; // 循环覆盖
//     if (buf->count < HISTORY_LEN) buf->count++;  // 计数不超过3
// }

// // 获取第n帧历史数据（n=0：最新，n=1：上一帧，n=2：上两帧）
// GimbalDataFrame HistoryBuffer_Get(GimbalHistoryBuffer *buf, uint8_t n) {
//     if (n >= buf->count) return buf->data[0]; // 不足时返回最新帧
//     uint8_t idx = (buf->index - 1 - n + HISTORY_LEN) % HISTORY_LEN;
//     return buf->data[idx];
// }

// // 从3次历史数据计算加速度
// // 【核心改造1】用3帧历史实际速度拟合加速度（匀加速模型的核心）
// float Calc_Acc_From_History(GimbalHistoryBuffer *buf) {
//     if (buf->count < HISTORY_LEN) return 0.0f; // 不足3帧返回0
    
//     // 获取3帧实际速度：v0（最新）、v1（上一帧）、v2（上两帧）
//     float v0 = HistoryBuffer_Get(buf, 0).meas_vel;
//     float v1 = HistoryBuffer_Get(buf, 1).meas_vel;
//     float v2 = HistoryBuffer_Get(buf, 2).meas_vel;
    
//     // 二阶差分算平均加速度（更稳定，抗噪声）
//     float a1 = SAFE_DIV(v0 - v1, dt);
//     float a2 = SAFE_DIV(v1 - v2, dt);
//     float avg_acc = (a1 + a2) / 2.0f;
    
//     // 加速度限幅（避免异常值）
//     return LIMIT_VAL(avg_acc, -500.0f, 500.0f); // 500°/s2，根据你的云台调整
// }


void weighted_filter_init(WeightedFilter *filter,float alpha,uint8_t size) {
    memset(filter->buffer, 0, sizeof(filter->buffer));
    filter->index = 0;
    filter->ewma_value = 0;
		filter->oldest = 0;
		filter->alpha = alpha;
		filter->size = size;//窗口长度，即滤波器往回保留多少个历史采样点
		filter->residual = powf((1 - filter->alpha),filter->size-1);
}

float ewma_filter_update(WeightedFilter *filter, float input) {
	  
	  filter->ewma_value -= filter->oldest * filter->residual  * filter->alpha; 
	  filter->ewma_value += input * filter->residual  * filter->alpha; 

    filter->buffer[filter->index] = input;
    filter->index = (filter->index + 1) % filter->size;
    filter->oldest = filter->buffer[filter->index];

		
    filter->ewma_value = filter->alpha * input + (1 - filter->alpha) * filter->ewma_value;
	
    if( fabs(filter->oldest - filter->ewma_value) < 0.08* fabs(filter->ewma_value))
		return filter->ewma_value;
    else return input;
}

