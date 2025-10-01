/**
 ******************************************************************************
  * @file           : AGV_chassis.c
  * @brief          : 舵轮底盘运动学解算
  * @author			: cai
  * @version        : 2025.5.29 debuging
  *                   2025.6.10 上车验证通过
  ******************************************************************************
  * @attention
  * 舵轮底盘所有电机挂载在一个can线上，需要在上位机和下位机都修改速率为500k
  * 
  * 目前舵轮底盘初始化数值的方向是vy方向(不分正负)
  * 底盘解算示例图如下
  * 
  *         vx
  * 
  * 
  * vy              -vy
  * 
  * 
  *         -vx
  * 
  * 
  ******************************************************************************** 
  *
  ********************************************************************************
 */
#include "AGV_chassis.h"


fp32 Chassis_angle_Init[4];
AGV_chassis_t* AGV_chassis;
//pid_t pid_angle_string[4];
double MinPosHelm(float expectations, float feedback, float *speed, float maxspeed, float maxpos)
{
    // x1当前位置
    // x2当前位置的对半位置
    // x3反馈位置
    double x1 = 0, x2 = 0, x3 = 0;
//    double tempcin = fmod(expectations, maxpos);
	
    double tempcin = expectations;
	if (maxpos != 0) {
		tempcin = fmod(tempcin, maxpos);
		if (tempcin < 0) tempcin += maxpos; // 确保结果在[0,maxpos)范围内
	}
	x1 = tempcin;
    x2 = tempcin + 8191 / 2;
    x3 = feedback;
    if (tempcin < 0)
        x3 -= maxpos;
    // 过0处理
    if (x1 - x3 < -maxpos / 2)
        x1 += maxpos;

    if (x1 - x3 > maxpos / 2)
        x1 -= maxpos;

    if (x2 - x3 < -maxpos / 2)
        x2 += maxpos;

    if (x2 - x3 > maxpos / 2)
        x2 -= maxpos;

    // 两个最小角度
    int minangle1 = 0, minangle2 = 0;
    minangle1 = fabs(x1 - x3);
    minangle2 = fabs(x2 - x3);
    // 角度比较，看选择哪个角度
    if (minangle1 <= minangle2)
    {
        tempcin = x1;
        *speed = *speed;
    }
    else
    {
        tempcin = x2;
        *speed = -*speed;
    }
    return tempcin;
}

float Zero_crossing_processing(float expectations, float feedback, float maxpos)
{
    float tempcin = expectations;
    if (maxpos != 0)
    {
        tempcin = fmod(expectations, maxpos);
        float x1 = feedback;
        if (tempcin < 0)
            x1 -= maxpos;
        // 过0处理
        if (tempcin - feedback < -maxpos / 2)
            tempcin += maxpos;
        if (tempcin - feedback > maxpos / 2)
            tempcin -= maxpos;
    }
    return tempcin;
}
#ifndef SATURATE
#define SATURATE(_IN, _MIN, _MAX) {\
	if (_IN < _MIN)\
	_IN = _MIN;\
	else if (_IN > _MAX)\
	_IN = _MAX;\
   }
#endif
float sin_t;
uint32_t ms;
float hz;
uint8_t is_sin;
uint16_t pos;
float ude_tar;
float angle_6020[4];
float tempvx[4] = {0}, tempvy[4] = {0}, tempvw = 0;
void AGV_calc(AGV_chassis_t* AGV,float vx, float vy, float vw, float MaxSpeed){
//void AGV_calc(float vx, float vy, float vw, float MaxSpeed){
//  	// 特殊角度
	float _angle = 45 * 3.14f / 180.0f;

	    // vw削弱逻辑
    const float VW_THRESHOLD = 2.0f;  // 可调整的阈值
    float vw_scale = 1.0f;            // 角速度的缩放因子
    float vxy_scale = 1.0f;           // 线速度的增强因子
    
    // 当vw超过阈值时调整缩放因子
    if (fabs(vw) > VW_THRESHOLD) {
        // 计算角速度的削弱系数，可以根据需要调整公式
        vw_scale = VW_THRESHOLD / fabs(vw) + 0.5f;  // 例如：高速时削弱到50%以上
        // 同时加强线速度的影响
        vxy_scale = 1.0f + (fabs(vw) - VW_THRESHOLD) * 0.1f;  // 随vw增加而增强vx/vy
    }
    
    // 应用缩放
//    tempvw = -vw
	 tempvw = -vw;
	
	for (char i = 0; i < 4; i++)
	{
		tempvx[i] = -vx;
		tempvy[i] = -vy;
	}

	tempvy[0] = tempvy[0] - tempvw * cosf(_angle);
	tempvy[1] = tempvy[1] + tempvw * cosf(_angle);
	tempvy[2] = tempvy[2] + tempvw * cosf(_angle);
	tempvy[3] = tempvy[3] - tempvw * cosf(_angle);
	// 线速度vx                      
	tempvx[0] = tempvx[0] - tempvw * sinf(_angle);
	tempvx[1] = tempvx[1] - tempvw * sinf(_angle);
	tempvx[2] = tempvx[2] + tempvw * sinf(_angle);
	tempvx[3] = tempvx[3] + tempvw * sinf(_angle);
//	//*x是比例
	AGV->wheel_speed[0] = sqrt(tempvy[0] * tempvy[0] + tempvx[0] * tempvx[0]) / 784.0f * MaxSpeed;
	AGV->wheel_speed[1] = sqrt(tempvy[1] * tempvy[1] + tempvx[1] * tempvx[1]) / 784.0f * MaxSpeed;
	AGV->wheel_speed[2] = sqrt(tempvy[2] * tempvy[2] + tempvx[2] * tempvx[2]) / 784.0f * MaxSpeed;
	AGV->wheel_speed[3] = sqrt(tempvy[3] * tempvy[3] + tempvx[3] * tempvx[3]) / 784.0f * MaxSpeed;
	// 解算角度
	AGV->steer_angle[0] = atan2(tempvx[0], tempvy[0]) * 180 / 3.14 * 8191 / 360;
	AGV->steer_angle[1] = atan2(tempvx[1], tempvy[1]) * 180 / 3.14 * 8191 / 360;
	AGV->steer_angle[2] = atan2(tempvx[2], tempvy[2]) * 180 / 3.14 * 8191 / 360;
	AGV->steer_angle[3] = atan2(tempvx[3], tempvy[3]) * 180 / 3.14 * 8191 / 360;
	if (vx == 0 && vy == 0 && vw == 0) {
		for (int i = 0; i < 4; i++) {
			// 保持当前角度，避免无效计算
			AGV->steer_angle[i] = AGV->steer_motor[i]->encoder_value;
		}
		return;
	}
	
    // 储存最小角判断的速度
    for (int i = 0; i < 4; i++) {
        AGV->spd[i] = AGV->wheel_speed[i];
    }

    // 储存最小角判断的角??
    for (int i = 0; i < 4; i++) {
        AGV->angle[i] = AGV->steer_angle[i];
    }

    // 进行最小角判断
    AGV->getMinPos[0] =
        MinPosHelm(AGV->angle[0]+ Chassis_angle_Init[0],
                         AGV->steer_motor[0]->encoder_value, &AGV->spd[0], 16384, 8192);
    AGV->getMinPos[1] =
        MinPosHelm(AGV->angle[1]+ Chassis_angle_Init[1],
                         AGV->steer_motor[1]->encoder_value, &AGV->spd[1], 16384, 8192);
    AGV->getMinPos[2] =
        MinPosHelm(AGV->angle[2]+ Chassis_angle_Init[2],
                         AGV->steer_motor[2]->encoder_value, &AGV->spd[2], 16384, 8192);
    AGV->getMinPos[3] =
        MinPosHelm(AGV->angle[3]+ Chassis_angle_Init[3],
                         AGV->steer_motor[3]->encoder_value, &AGV->spd[3], 16384, 8192);

    if (is_sin == 1) {
        sin_t   = 4096 + sinf(2 * 3.1415926 * ms * 0.001 * hz) * 4000;
        ude_tar = 4096 + sinf(2 * 3.1415926 * ms * 0.001 * hz) * 4000;
        ms++;
    } else
        sin_t = pos;

    // 过零处理         //发现直接用for会使电机??
    // for(int i = 0; i < 4; i++)
    // {
    //    chassis_move.Zero_cross[i] = Zero_crossing_processing(AGV->getMinPos[i],
    //    Motor6020.GetAngleFeedback(i), 8192);
    // }
    AGV->Zero_cross[0] = Zero_crossing_processing(
        AGV->getMinPos[0], AGV->steer_motor[0]->encoder_value, 8192);
    AGV->Zero_cross[1] = Zero_crossing_processing(
        AGV->getMinPos[1], AGV->steer_motor[1]->encoder_value,  8192);
    AGV->Zero_cross[2]= Zero_crossing_processing(
        AGV->getMinPos[2], AGV->steer_motor[2]->encoder_value,  8192);
    AGV->Zero_cross[3] = Zero_crossing_processing(
        AGV->getMinPos[3], AGV->steer_motor[3]->encoder_value,  8192);

	for(int i = 0; i < 4; i++)
	{
//		SATURATE(AGV->Zero_cross[i] ,1,ENC_RES_GM6020);
        AGV->wheel_motor[i]->is_enable =1;
		AGV->steer_motor[i]->is_enable =1;
	}
}



float Round_Error(float expectations, float ERR, float maxpos)
{
    double tempcin = expectations;
    if (maxpos != 0)
    {
        // 过0处理
        if (ERR < -maxpos / 2)
            tempcin = 0;
        if (ERR > maxpos / 2)
            tempcin = 0;
    }
    return tempcin;
}
