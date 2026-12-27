#ifndef Kalman_H
#define Kalman_H

#include "main.h"
#include "math.h"
#include <stdbool.h>

#define MOVING_AVERAGE_SIZE 5

#define HISTORY_LEN 3  // 缓存3次数据
typedef struct {
    float meas_pos;        // 编码器实际位置（测量值）
    float meas_vel;        // 编码器实际速度（反馈值）
    float pos_zero;        // 零点位置
} GimbalDataFrame;


// 云台预测卡尔曼 (Attitude Kalman)
typedef struct {
    float x[2];      // 状态: [云台角度 θ, 云台角速度 ω]
    float P[2][2];   // 协方差矩阵
    float F[2][2];   // 状态转移矩阵
    float B[2];      // 控制矩阵
    float Q[2][2];   // 过程噪声 (预测云台运动的不确定性)
    float R[2][2];   // 测量噪声 (MPU6050的噪声)
    bool is_error;    // 是否初始化
} KF_t;

typedef struct {
    float buffer[MOVING_AVERAGE_SIZE];  
    uint8_t index;                      
	float alpha;
    float ewma_value;                   
	float oldest;
	float residual;
	uint8_t size;                      
} WeightedFilter;



void weighted_filter_init(WeightedFilter *filter,float alpha,uint8_t size);
float ewma_filter_update(WeightedFilter *filter, float input);
float AttitudeKF_PredictAhead(KF_t *kf,GimbalDataFrame *gimbal_data ,float u, float dt, int predict_steps) ;
void Kalman_Init(KF_t *kf, float dt);

#endif
