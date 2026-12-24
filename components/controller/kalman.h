#ifndef __KALMAN_H__
#define __KALMAN_H__

#include "struct_typedef.h"

typedef struct
{
    float x;    // 估计值
    float P;    // 估计方差（不确定度）
    float Q;    // 过程噪声
    float R;    // 观测噪声
} Kalman1D_TypeDef;

#endif