#include "kalman.h"
#include "main.h"

void Kalman1D_Init(Kalman1D_TypeDef *kf, float init_x, float init_P, float Q, float R)
{
    kf->x = init_x;
    kf->P = init_P;
    kf->Q = Q;
    kf->R = R;
}

// 输入 z：本次传感器测量值，返回滤波结果
float Kalman1D_Update(Kalman1D_TypeDef *kf, float z)
{
    // 1. 预测步
    float x_pred = kf->x;
    float P_pred = kf->P + kf->Q;

    // 2. 计算卡尔曼增益
    float K = P_pred / (P_pred + kf->R);

    // 3. 更新（校正）
    kf->x = x_pred + K * (z - x_pred);

    // 4. 更新方差
    kf->P = (1.0f - K) * P_pred;

    return kf->x;
}