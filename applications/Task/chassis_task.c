/**
	*****************************************
	* @file chassis_task.c
	* @author techx电控白菜
	* @brief 底盘任务
	* @version 1.0
	* @date 2025-06-02
	* 
	* @copyright Copyright (c) 2025
	*
	******************************************
 **/	


#include "chassis_task.h"

#define SATURATE(_IN, _MIN, _MAX) {\
 if (_IN < _MIN)\
 _IN = _MIN;\
 else if (_IN > _MAX)\
 _IN = _MAX;\
} 

chassis_move_t chassis_move;  //底盘运动数据

TD Td_cal;

pid_type_def auto_pid= {
    .mode = PID_POSITION,       // 使用位置式PID
    .Kp = 2.0f,               // 比例系数（需要根据实际调试）
    .Ki = 0.01f,                // 积分系数
    .Kd = 0.05f,               // 微分系数
    .max_out = 100.0f,        // 最大输出限制（根据底盘最大转速调整）
    .max_iout = 20.0f,        // 最大积分限制
    // 其他成员初始化为0
    .set = 0.0f,
    .fdb = 0.0f,
    .out = 0.0f,
    .Pout = 0.0f,
    .Iout = 0.0f,
    .Dout = 0.0f,
    .Dbuf = {0},
    .error = {0}
};
//遥控器限位
#define rc_deadband_limit(input, output, dealine)        \
    {                                                    \
        if ((input) > (dealine) || (input) < -(dealine)) \
        {                                                \
            (output) = (input);                          \
        }                                                \
        else                                             \
        {                                                \
            (output) = 0;                                \
        }                                                \
    }

#if INCLUDE_uxTaskGetStackHighWaterMark
uint32_t chassis_high_water;
#endif

/**
  * @brief 底盘任务（2ms周期）
  * @param 无
  * @retval 无
  */		
void Chassis_Task(void *argument) {

		//底盘部分的初始化
	osDelay(1000);
	Chassis_init(&chassis_move);

    while (1) {
        // 模式处理
//        switch (g_system_state.control_mode) {
//            case MODE_LAUNCH:
//								if(g_system_state.operate_mode == OPERATE_AUTO && g_system_state.function_mode== FUNCTION_STATIONARY){
//												set_chassis_stop();
//								}	else{
                handle_launch_mode(&chassis_move ,&Jetson_r);
		
		
//                }								
//                break;		
//            case MODE_ARM:
//								if(g_system_state.operate_mode == OPERATE_AUTO && g_system_state.function_mode== FUNCTION_STATIONARY){
//											set_chassis_stop();
//								}	else{
//                handle_arm_mode(&chassis_move);
//                }
//								break;
//            default:
//                set_chassis_stop();
//                break;
//        }
        
		AGV_task(&chassis_move.motor);
        vofa_chassis_data();
        osDelay(CHASSIS_CONTROL_TIME_MS);
#if INCLUDE_uxTaskGetStackHighWaterMark
    chassis_high_water = uxTaskGetStackHighWaterMark(NULL);
#endif
    }
}


void TD_calc(TD* cal,float in)
{
	cal->in = in;
	cal->x1 += cal->x2 * cal->h;
	cal->x2 += (-2.0f * cal->r * cal->x2 - cal->r * cal->r * (cal->x1 - cal->in)) * cal->h;
	
}

fp32 pid_num[3] = {0,0,0};
/**
  * @brief 底盘初始化
  * @param 底盘运动数据指针
  * @retval 无
  */
void Chassis_init(chassis_move_t *chassis_move_init) {
    
		//获取遥控器数据
		chassis_move.chassis_rc = get_remote_control_point();
	
		
		// 电机映射
    chassis_move.motor.wheel_motor[0] = &can1motor_201;  // 左前电机CAN1 ID 0x201
    chassis_move.motor.wheel_motor[1] = &can1motor_202;  // 左后电机CAN1 ID 0x202
    chassis_move.motor.wheel_motor[2] = &can1motor_203;  // 右后电机CAN1 ID 0x203
    chassis_move.motor.wheel_motor[3] = &can1motor_204;  // 右前电机CAN1 ID 0x204
//	motor_test = &can1motor_201;
//	motor_test->is_enable = 1;
	chassis_move.motor.steer_motor[0] = &can1motor_205;  // 左前电机CAN1 ID 0x205
    chassis_move.motor.steer_motor[1] = &can1motor_206;  // 左后电机CAN1 ID 0x206
    chassis_move.motor.steer_motor[2] = &can1motor_207;  // 右后电机CAN1 ID 0x207
    chassis_move.motor.steer_motor[3] = &can1motor_208;  // 右前电机CAN1 ID 0x208
	
//		//底盘电机PID初始化
//    const fp32 pid_speed[3] = {MOTOR_SPEED_KP, MOTOR_SPEED_KI, MOTOR_SPEED_KD};  
	const fp32 pid_speed[3] = {1200, 5, 5}; 
	const fp32 pid_6020[3] = {70, 0, 2};
	
	Chassis_angle_Init[0] = CHASSIS_6020_1_Y_ANGLE;
	Chassis_angle_Init[1] = CHASSIS_6020_2_Y_ANGLE;
	Chassis_angle_Init[2] = CHASSIS_6020_3_Y_ANGLE;
	Chassis_angle_Init[3] = CHASSIS_6020_4_Y_ANGLE;

	for(int i = 0;i<4;i++){
//		Chassis_angle_Init[i] = chassis_move.motor.steer_motor[i]->encoder_value;
		
		chassis_move.motor.steer_angle[i] = 0;
		chassis_move.motor.wheel_angle[i] = 0;
		chassis_move.motor.wheel_angle_last[i] = 0;
		chassis_move.motor.FF_Zero_cross[i] = 0;
		chassis_move.motor.Zero_cross[i] = 0;
		chassis_move.motor.getMinPos[i] = 0;
		chassis_move.motor.wheel_speed[i] = 0;
		chassis_move.motor.angle[i] = Chassis_angle_Init[i];
		chassis_move.motor.spd[i] = 0;
		chassis_move.motor.steer_motor[i]->input = 0;
		chassis_move.motor.steer_motor[i]->angle_set = chassis_move.motor.steer_motor[i]->encoder_value;
	}
    for (uint8_t i = 0; i < 4; i++) {
		
        PID_init(&chassis_move.motor.chassis_motor_pid[i], PID_POSITION, pid_speed, 16000.0f, 800.0f);
//		PID_init(&chassis_move.motor.steer_spd_pid[i], PID_POSITION, pid_6020, 10000.0f, 80.0f);
		PID_init(&chassis_move.motor.steer_pos_pid[i], PID_POSITION, pid_6020, 10000.0f, 50.0f);


    }
		//滤波的参数
		const static fp32 chassis_x_order_filter[1] = {CHASSIS_ACCEL_X_NUM};
    const static fp32 chassis_y_order_filter[1] = {CHASSIS_ACCEL_Y_NUM};
		//用一阶滤波代替斜波函数生成
    first_order_filter_init(&chassis_move_init->chassis_cmd_slow_set_vx, CHASSIS_CONTROL_TIME, chassis_x_order_filter);
    first_order_filter_init(&chassis_move_init->chassis_cmd_slow_set_vy, CHASSIS_CONTROL_TIME, chassis_y_order_filter);
		//最大 最小速度
		chassis_move.vx_max_speed = NORMAL_MAX_CHASSIS_SPEED_X;
		chassis_move.vx_min_speed =-NORMAL_MAX_CHASSIS_SPEED_X;
		
		chassis_move.vy_max_speed =	NORMAL_MAX_CHASSIS_SPEED_Y;
		chassis_move.vy_min_speed =-NORMAL_MAX_CHASSIS_SPEED_Y;
	
		
}

/**
  * @brief          根据遥控器通道值，计算纵向和横移速度
  * @param[out]     vx_set: 纵向速度指针
  * @param[out]     vy_set: 横向速度指针
  * @param[out]     chassis_move_rc_to_vector: "chassis_move" 变量指针
  * @retval         none
  */
void chassis_rc_to_control_vector(fp32 *vx_set, fp32 *vy_set,chassis_move_t *chassis_move_rc_to_vector)
{
    if (chassis_move_rc_to_vector == NULL || vx_set == NULL || vy_set == NULL)
    {
        return;
    }

    // 遥控器死区限制
    fp32 vx_channel = 0, vy_channel = 0;
	fp32 vx_set_channel = 0, vy_set_channel = 0;
    rc_deadband_limit(chassis_move_rc_to_vector->chassis_rc->rc.ch[1], vx_channel, CHASSIS_RC_DEADLINE);
    rc_deadband_limit(chassis_move_rc_to_vector->chassis_rc->rc.ch[0], vy_channel, CHASSIS_RC_DEADLINE);	
	
    // 计算纵向和横向速度
    vx_set_channel = -vx_channel * CHASSIS_VX_RC_SEN;
    vy_set_channel = vy_channel * CHASSIS_VY_RC_SEN;

	*vx_set = vx_set_channel;
    *vy_set = vy_set_channel;

}

float yaw_w = 0;
float pid_correction = 0;

/**
  * @brief 发射模式下的底盘控制
  * @param chassis_move_rc_to_vector: 底盘运动数据指针
  * @param Jetson_r: Jetson数据指针
  * @retval 无
  */
static void handle_launch_mode(chassis_move_t *chassis_move_rc_to_vector, Jetson_data *Jetson_r)
{
    if (chassis_move_rc_to_vector == NULL)
    {
        return;
    }

    fp32 vx_set = 0.0f, vy_set = 0.0f;
    chassis_rc_to_control_vector(&vx_set, &vy_set, chassis_move_rc_to_vector);
		
		//速度限幅
//	chassis_move_rc_to_vector->vx	=	fp32_constrain(vx_set, chassis_move_rc_to_vector->vx_min_speed, chassis_move_rc_to_vector->vx_max_speed);
//	chassis_move_rc_to_vector->vy	=	fp32_constrain(vy_set, chassis_move_rc_to_vector->vy_min_speed, chassis_move_rc_to_vector->vy_max_speed);
	chassis_move_rc_to_vector->vx = vx_set;
	chassis_move_rc_to_vector->vy = vy_set;
    if (g_system_state.operate_mode == OPERATE_AUTO && g_system_state.function_mode == FUNCTION_AIM_ON)
    {
        // 上位机控制接口
				float yaw_set = Jetson_r->yaw_angle / 60 * 784.0f * 8 * CHASSIS_WZ_RC_SEN;
//				float yaw_set = yaw_w;
//				if(fabs(yaw_set)<0.1f)
//					auto_pid.Iout = 0;
//				pid_correction = PID_calc(&auto_pid,yaw_set,0)/50*(-1);


        chassis_move_rc_to_vector->wz = pid_correction;
    }
    else
    {
//		fp32 wz_channel = 0;
		chassis_move_rc_to_vector->wz = -chassis_move_rc_to_vector->chassis_rc->rc.ch[3] * CHASSIS_WZ_RC_SEN;

//		first_order_filter_cali(&chassis_move_rc_to_vector->chassis_cmd_slow_set_vy, wz_channel);
//        chassis_move_rc_to_vector->wz = chassis_move_rc_to_vector->chassis_cmd_slow_set_vx.out;
    }
}


/**
  * @brief 停止底盘控制
  * @param 无
  * @retval 无
  */
static void set_chassis_stop(void) {
	if(g_system_state.shoot_status == MODE_NONE)
	{		
		for (uint8_t i = 0; i < 4; i++) 
		{
		  PID_clear(&chassis_move.motor.chassis_motor_pid[i]);
		  chassis_move.motor.wheel_motor[i]->is_enable = 0;
		}
	}
		chassis_move.vx =0;
		chassis_move.vy =0;
		chassis_move.wz =0;
}

void AngleLoop_int (int16_t* angle ,int16_t max){
	while((*angle<-(max/2)) ||(*angle>(max/2)))
	{
		if(*angle<-(max/2))
		{
			*angle+=max;
		}
		else if(*angle>(max/2))
		{
			*angle-=max;
		}
  }
}

 void AngleLoop_f (float* angle ,float max){
	while((*angle<-(max/2)) ||(*angle>(max/2)))
	{
		if(*angle<-(max/2))
		{
			*angle+=max;
		}
		else if(*angle>(max/2))
		{
			*angle-=max;
		}
  }
}
 
/**
  * @brief  找出两角的较小差值
  * @param  角1，角2
  * @retval 
  * @attention 
  */
 float Find_min_Angle(int16_t angle1,float angle2)
 {
       float err;
     err = (float)angle1 - angle2;
     if(fabs(err) > 4096)
     
     {
         err = 8192 - fabs(err);
     }
     return err;
 }
 

void AGV_task(AGV_chassis_t* AGV)
{


  AGV_calc(&chassis_move.motor,chassis_move.vx,chassis_move.vy,chassis_move.wz,4000);

	if(chassis_move.vx == 0 && chassis_move.vy == 0 && chassis_move.wz == 0 )//摇杆回中时
    {
		
        for(int i=0;i<4;i++){
//			chassis_move.motor.steer_motor[i]->angle_set = AGV->steer_motor[i]->encoder_value;
//			chassis_move.motor.steer_motor[i]->angle_set = AGV->wheel_angle_last[i];
			chassis_move.chassis_motor_speed[i] = chassis_move.motor.wheel_motor[i]->actual_rpm * CHASSIS_MOTOR_RPM_TO_VECTOR_SEN;        
			chassis_move.motor.steer_motor[i]->input = PID_calc(&chassis_move.motor.steer_pos_pid[i],chassis_move.motor.steer_motor[i]->encoder_value,AGV->wheel_angle_last[i]);
			chassis_move.motor.wheel_motor[i]->input = PID_calc(&chassis_move.motor.chassis_motor_pid[i], chassis_move.chassis_motor_speed[i], 0);
		}
    }
    else
    {
        for(int i=0;i<4;i++)
        {
            chassis_move.motor.steer_motor[i]->angle_set = AGV->Zero_cross[i];
            AGV->wheel_angle_last[i] = AGV->steer_motor[i]->encoder_value;
//			AGV->wheel_angle_last[i] = AGV->Zero_cross[i];
		  chassis_move.chassis_motor_speed[i] = chassis_move.motor.wheel_motor[i]->actual_rpm * CHASSIS_MOTOR_RPM_TO_VECTOR_SEN;        
		  chassis_move.motor.steer_motor[i]->input = PID_calc(&chassis_move.motor.steer_pos_pid[i],chassis_move.motor.steer_motor[i]->encoder_value,chassis_move.motor.steer_motor[i]->angle_set);
		  chassis_move.motor.wheel_motor[i]->input = PID_calc(&chassis_move.motor.chassis_motor_pid[i], chassis_move.chassis_motor_speed[i], chassis_move.motor.spd[i]);
        }

    }
//	for (uint8_t i = 0; i < 4; i++) {

////		if(chassis_move.chassis_rc->rc.ch[0] == 0 && chassis_move.chassis_rc->rc.ch[1] == 0 && chassis_move.chassis_rc->rc.ch[3] == 0)chassis_move.motor.steer_motor[i]->input = 0;
////		if(chassis_move.vx == 0 && chassis_move.vy == 0 && chassis_move.wz == 0)chassis_move.motor.steer_motor[i]->input = 0;

//    }
}


/**
  * @brief 底盘调参，向vofa发送数据
  * @param 无
  * @retval 无
  */
void vofa_chassis_data(void)
{
		/***********************************向vofa发送数据************************************************/
		
		//底盘电机的参数：
		vofa_send_data[0] = chassis_move.motor.Zero_cross[0];
		vofa_send_data[1] = chassis_move.motor.steer_motor[0]->encoder_value ;
		vofa_send_data[2] = chassis_move.motor.Zero_cross[1];
		vofa_send_data[3] = chassis_move.motor.steer_motor[1]->encoder_value ;
		vofa_send_data[4] = chassis_move.motor.Zero_cross[2];
		vofa_send_data[5] = chassis_move.motor.steer_motor[2]->encoder_value ;
		vofa_send_data[6] = chassis_move.motor.Zero_cross[3];
		vofa_send_data[7] = chassis_move.motor.steer_motor[3]->encoder_value ;
		
		//遥控器
//		vofa_send_data[0] = chassis_move.chassis_rc->rc.ch[0];
//		vofa_send_data[1] = chassis_move.chassis_rc->rc.ch[1];
//		vofa_send_data[2] = chassis_move.chassis_rc->rc.ch[2];
//		vofa_send_data[3] = chassis_move.chassis_rc->rc.ch[3];
//		vofa_send_data[4] = chassis_move.motor.Zero_cross[2];
//		vofa_send_data[5] = chassis_move.motor.steer_motor[2]->encoder_value ;
//		vofa_send_data[6] = chassis_move.motor.Zero_cross[3];
//		vofa_send_data[7] = chassis_move.motor.steer_motor[3]->encoder_value ;
		/*************************************************************************************************/
}




