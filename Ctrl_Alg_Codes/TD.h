#ifndef TD_H
#define TD_H

#include "main.h"
#include "math.h"


/**
 * @brief 微分跟踪器结构体，用于存储滤波后的信号、微分信号、快速因子和离散化时间步长
 */
typedef struct {
    float x1;   // 滤波后的信号
    float x2;   // 微分信号
    float r;    // 快速因子
    float h;    // 离散化时间步长
} TD;


extern void TD_Init(TD* td, float r, float h);
extern float TD_Update(TD* td, float u);  // 返回 x1（滤波值）
extern float TD_GetDerivative(TD* td);    // 返回 x2（微分值

#endif
