#ifndef AGV_CHASSIS_H
#define AGV_CHASSIS_H


#include "main.h"
#include "DjiMotor.h"
#include "remote_control.h"
#include "user_lib.h"
#include "pid.h"
#include "math.h"

typedef struct 
{
	DjiMotor* wheel_motor[4];  		//底盘电机映射
	DjiMotor* steer_motor[4];  		//舵向电机映射
	float 	  wheel_speed[4];					//底盘解算的值
	float	  steer_angle[4];
    pid_type_def chassis_motor_pid[4];      //电机速度PID
	pid_type_def steer_spd_pid[4];      //电机速度PID
	pid_type_def steer_pos_pid[4];		//电机角度PID
	float getMinPos[4];
	float Zero_cross[4];
    float FF_Zero_cross[4];
	float wheel_angle[4];     //6020编码器目标角度
	float wheel_angle_last[4];
	float angle[4];				        //舵向角度实际值
    float spd[4];				

}AGV_chassis_t;


void AGV_calc(AGV_chassis_t* AGV,float vx, float vy, float vw, float MaxSpeed);
float Zero_crossing_processing(float expectations, float feedback, float maxpos);
double MinPosHelm(float expectations, float feedback, float *speed, float maxspeed, float maxpos);
float Round_Error(float expectations, float ERR, float maxpos);
double PID_FeedUpData(float feedback);

#endif

