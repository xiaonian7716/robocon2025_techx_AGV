#include "TD.h"


/**
 * @brief 初始化微分跟踪器
 * @param td 微分跟踪器结构体指针
 * @param r 快速因子，用于控制滤波速度和精度，值越大滤波越快但可能会引入更多高频噪声
 * @param h 离散化时间步长，通常与系统的采样周期一致
 */
void TD_Init(TD* td, float r, float h) {
    td->x1 = 0; // 初始化滤波后的信号为0
    td->x2 = 0; // 初始化微分信号为0
    td->r = r;  // 设置快速因子
    td->h = h;  // 设置离散化时间步长
}


/**
 * @brief 更新微分跟踪器的状态，并返回滤波后的信号
 * @param td 微分跟踪器结构体指针
 * @param u 输入信号
 * @return 返回滤波后的信号x1
 */
float TD_Update(TD* td, float u) {
    // 更新滤波后的信号x1，基于当前微分信号x2和离散化时间步长h
    td->x1 += td->x2 * td->h;
    
    // 更新微分信号x2，基于快速因子r、当前滤波后的信号x1与输入信号u的差值以及离散化时间步长h
    // 公式中的-2.0f * td->r * td->x2项用于引入阻尼，防止系统振荡
    // td->r * td->r * (td->x1 - u)项用于计算输入信号与滤波后信号的误差，并通过快速因子r进行加权
    td->x2 += (-2.0f * td->r * td->x2 - td->r * td->r * (td->x1 - u)) * td->h;
    
    // 返回滤波后的信号x1
    return td->x1;
}


/**
 * @brief 获取微分信号
 * @param td 微分跟踪器结构体指针
 * @return 返回微分信号x2
 */
float TD_GetDerivative(TD* td) {
    // 返回微分信号x2
    return td->x2;
}

