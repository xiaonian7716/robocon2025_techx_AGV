#ifndef CHASSIS_TASK_H
#define CHASSIS_TASK_H

#include "main.h"
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "DjiMotor.h"
#include "remote_control.h"
#include "state_remote.h"
#include "user_lib.h"
#include "pid.h"
#include <math.h>  
#include "vofa.h"
#include "math.h"
#include "AGV_chassis.h"

//底盘控制时间频率参数
#define CHASSIS_TASK_INIT_TIME 357												// 底盘任务初始化时间（单位：毫秒）
#define CHASSIS_CONTROL_TIME_MS 2													//底盘任务控制间隔 2ms
#define CHASSIS_CONTROL_TIME 0.002f												//底盘任务控制间隔 0.002s
#define CHASSIS_CONTROL_FREQUENCE (1/CHASSIS_CONTROL_TIME)//底盘任务控制频率,500.0f

// 遥控器死区限制阈值	
#define CHASSIS_RC_DEADLINE 30

// M3508电机转速（469RPM）速度到底盘速度的转换系数
#define M3508_MOTOR_RPM_TO_VECTOR	0.0005534975843702484423545808065f		//计算：2π×轮子半径 / 减速比×60；单位转换：RPM → 转/秒（÷60），周长计算（×2π）
#define CHASSIS_MOTOR_RPM_TO_VECTOR_SEN M3508_MOTOR_RPM_TO_VECTOR

//单个底盘电机最大速度限制
#define MAX_WHEEL_SPEED 1.7f

//速度转换系数
//底盘运动过程最大前进速度
#define NORMAL_MAX_CHASSIS_SPEED_X 1.0f		//单位: m/s
//底盘运动过程最大平移速度
#define NORMAL_MAX_CHASSIS_SPEED_Y 1.0f		//单位: m/s
#define NORMAL_MAX_CHASSIS_SPEED_Z 1.0f	//单位: rad/s	

// 速度转换系数，转化成车体前进速度（m/s）的比例
#define CHASSIS_VX_RC_SEN (NORMAL_MAX_CHASSIS_SPEED_X / 784.0f)		//单位: m/s
#define CHASSIS_VY_RC_SEN (NORMAL_MAX_CHASSIS_SPEED_Y / 784.0f)		//单位: m/s
// 速度转换系数，转化成车体旋转速度的比例
#define CHASSIS_WZ_RC_SEN (NORMAL_MAX_CHASSIS_SPEED_Z / 784.0f)		//单位: rad/s

// 底盘参数配置
#define WHEEL_RADIUS 0.1015f							//轮子半径(单位：米)
#define L 0.20f
#define W 0.25f
#define MOTOR_DISTANCE_TO_CENTER 0.27f		// 电机到底盘中心的距离（单位：米）

// PID参数配置
#define MOTOR_SPEED_KP   8000.0f
#define MOTOR_SPEED_KI   18.0f
#define MOTOR_SPEED_KD   0.0f

//一阶滤波参数
#define CHASSIS_ACCEL_X_NUM 0.1666666667f
#define CHASSIS_ACCEL_Y_NUM 0.3333333333f

#define wheel_rpm_ratio (MAX_RPM_M3508*REDUCTION_RATIO_M3508)
//根号
#define Sqrt2 1.4142135623730950488016887242097f

// 电机映射
extern DjiMotor* wheel_motor[4];

// 底盘运动数据结构体
typedef struct {

	remoter_t* chassis_rc; 				//遥控器;
	//AGV_chassis_t motor;
	AGV_chassis_t motor;	
	
	first_order_filter_type_t chassis_cmd_slow_set_vx;  //使用一阶低通滤波减缓设定值
	first_order_filter_type_t chassis_cmd_slow_set_vy;  //使用一阶低通滤波减缓设定值
	
    fp32 vx;                    // 纵向速度设定值（单位：m/s）
    fp32 vy;                    // 横向速度设定值（单位：m/s）
    fp32 wz;                    // 旋转速度设定值（单位：rad/s）
    fp32 vx_get;                    // 底盘实际速度 前进方向 前为正，单位 m/s
    fp32 vy_get;                   	// 底盘实际速度 左右方向 左为正，单位 m/s
    fp32 wz_get;                    // 底盘实际旋转角速度，逆时针为正 单位 rad/s
	fp32 vx_max_speed;  					//前进方向最大速度 单位m/s
	fp32 vx_min_speed;  					//后退方向最大速度 单位m/s
	fp32 vy_max_speed;  					//左方向最大速度 单位m/s
	fp32 vy_min_speed;  					//右方向最大速度 单位m/s
	fp32 chassis_motor_speed[4];	//底盘电机线速度,轮子的线速度（m/s）	
	fp32 chassis_motor_accel[4];	//底盘电机加速度
	
} chassis_move_t;


typedef struct{
	float in;
	float x1;
	float x2;
	float r;
	float h;
}TD;
#define CHASSIS_6020_1_Y_ANGLE  3864
#define CHASSIS_6020_2_Y_ANGLE  7118
#define CHASSIS_6020_3_Y_ANGLE  986
#define CHASSIS_6020_4_Y_ANGLE  4392

#define L_Forward_6020_ID 	0x205
#define L_Back_6020_ID		0x206
#define R_Back_6020_ID		0x207
#define R_Forward_6020_ID	0x208


// 函数声明
void Chassis_init(chassis_move_t *chassis_move_init);
void Chassis_Task(void *argument);

#ifndef PI
#define PI					3.14159265358979f
#endif

// 静态函数声明
static void handle_launch_mode(chassis_move_t *chassis_move_rc_to_vector ,Jetson_data *Jetson_r);
static void handle_arm_mode(chassis_move_t *chassis_move_rc_to_vector);
static void set_chassis_stop(void);
static void AGV_cal(void);
void chassis_rc_to_control_vector(fp32 *vx_set, fp32 *vy_set, chassis_move_t *chassis_move_rc_to_vector);
void chassis_updata(void);
void vofa_chassis_data(void);
void AGV_task(AGV_chassis_t* AGV);
#endif


