/**
 ******************************************************************************
  * @file           : Claw_task.c
  * @brief          : 拍球任务
  * @author			    : techx电控白菜
  * @version        : v1.1-2025.06.16  验证通过
  ********************************************************************************
 */

#include "Claw_task.h"
#include "cmsis_os.h"
#include "pid.h"


#define SATURATE(_IN, _MIN, _MAX) {\
 if (_IN < _MIN)\
 _IN = _MIN;\
 else if (_IN > _MAX)\
 _IN = _MAX;\
} 

#if INCLUDE_uxTaskGetStackHighWaterMark
uint32_t arm_high_water;
#endif
remoter_t *calw_rc; 
HAL_StatusTypeDef claw_status = HAL_OK;
/**
  * @brief 拍球任务（3ms周期）
  * @param argument: 空
  * @retval 无
  */
//主任务
uint8_t claw = 0;
float vel_temp = 0;
pid_type_def speed_pid = {0};
void Claw_Task(void *argument)
{		
	const fp32 pid_speed[3] = {1,0,0};
	
	 //空闲一段时间
    vTaskDelay(5);
	claw = 10;
	Claw_motor_init();
	PID_init(&speed_pid,PID_DELTA,pid_speed,100,10);
	claw = 11;

	while(1)
	{
		claw_status = mit_rc_ctrl(&hcan2,ak60,calw_rc);
//		claw_status = mit_rc_ctrl_vel(&hcan2,ak60,calw_rc);

//		vel_temp = (calw_rc->var.a)/784.0f;
//		ak60->send.tor = PID_calc(&speed_pid,ak60->recv.vel,vel_temp);
//		ak60->send.pos+= vel_temp;
//		mit_ctrl(&hcan2,ak60);
        vTaskDelay(3);

#if INCLUDE_uxTaskGetStackHighWaterMark
        arm_high_water = uxTaskGetStackHighWaterMark(NULL);
#endif
	}
}


/**
  * @brief 机械臂电机初始化函数，初始化"arm_motor"变量，包括pid初始化， 遥控器指针初始化，3508底盘电机指针初始化
  * @param 无
  * @retval 无
  */
void Claw_motor_init(void) 
{		
		// 获取遥控器
	claw = 20;
		calw_rc = get_remote_control_point();
	ak60 = malloc(sizeof(mit_motor));
			claw = 20;
		//使能电机
		mit_init(ak60,1);
	ak60->id = 1;
	claw = 21;
		mit_mode(1,motor_enable,&hcan2);
	claw = 22;
		ak60->kp = 2.5;	
	ak60->kd = 0.3;
	

}

HAL_StatusTypeDef mit_rc_ctrl(CAN_HandleTypeDef* hcan,mit_motor* motor,remoter_t *rc) 
{
    const float DEADZONE = 10.15f;      // 摇杆死区阈值
    const float MAX_ACCELERATION = 0.02f; // 最大加速度值
    const float RC_INPUT_RANGE = 784.0f; // 遥控通道最大输入范围
	
	const float MAX_POS = motor->InitPos + claw_range;    // 最大位置（需根据实际定义）
    const float MIN_POS = motor->InitPos;    // 最小位置

    // 获取遥控输入并计算加速度
    float rc_in = rc->var.a;
    float Pos_plus = 0;
		const float DECEL_RANGE_RATIO = 0.05f;  // 减速区占全程比例
    const float total_range = claw_range;  // 总行程范围
    float decel_range = total_range * DECEL_RANGE_RATIO; // 实际减速区长度
		
 /* 动态加速度计算 */
    if(fabs(rc_in) > DEADZONE) {
        // 计算有效输入量
        float effective_input = fabs(rc_in) - DEADZONE;
        float input_ratio = effective_input / (RC_INPUT_RANGE - DEADZONE);
        
        // 基础加速度计算
        float base_accel = input_ratio * MAX_ACCELERATION;
        
        //减速区逻辑 
//        float current_to_max = MAX_POS - Init_Pos;  // 距上限距离
//        float current_to_min = Init_Pos - MIN_POS;  // 距下限距离
		float current_to_max = MAX_POS - Pos_get;  // 距上限距离
        float current_to_min = Pos_get - MIN_POS;  // 距下限距离   
        
        // 计算减速系数（1.0表示无减速，0.0表示完全停止）
        float decel_factor = 1.0f;

        // 向上运动接近上限
        if(rc_in > 0 && current_to_min < decel_range) {
            decel_factor = current_to_min / decel_range; // 线性衰减
        }
        // 向下运动接近下限
        else if(rc_in < 0 && current_to_max < decel_range) {
            decel_factor = current_to_max / decel_range;
        }
        
        // 应用减速系数（使用平方曲线平滑过渡）
        //decel_factor = powf(fmaxf(decel_factor, 0.0f), 2.0f);
        Pos_plus = (rc_in < 0 ? 1.0f : -1.0f) * base_accel * decel_factor;
    }
		Pos_get += Pos_plus  ;
		SATURATE( Pos_get , MIN_POS, MAX_POS);
		
    //配置电机控制指令
	motor->send.pos = Pos_get;


    //发送控制指令并接收反馈
    return mit_ctrl(hcan,motor);
}

HAL_StatusTypeDef mit_rc_ctrl_vel(CAN_HandleTypeDef* hcan, mit_motor* motor, remoter_t *rc) 
{
    const float DEADZONE = 10.15f;           // 摇杆死区阈值
    const float RC_INPUT_RANGE = 784.0f;      // 遥控通道最大输入范围
    const float MAX_POS = motor->InitPos ;  // 最大位置
    const float MIN_POS = motor->InitPos - claw_range;               // 最小位置
    const float DECEL_RANGE_RATIO = 0.1f;    // 减速区占全程比例
    const float total_range = claw_range;     // 总行程范围
    const float decel_range = total_range * DECEL_RANGE_RATIO; // 实际减速区长度
    
    // 获取遥控输入
    float rc_in = -(rc->var.a);
    float vel_target = 0.0f;  // 最终目标速度
//    if(fabs(rc_in) > DEADZONE)
//	{
		// 计算当前位置
		float current_pos = motor->recv.pos;
		
		/* 动态速度限制计算 */
		if(fabs(rc_in) > DEADZONE) {
			// 计算有效输入量
			float effective_input = fabs(rc_in) - DEADZONE;
			float input_ratio = effective_input / (RC_INPUT_RANGE - DEADZONE);
			
			// 基础速度计算（归一化到-1.0到1.0范围）
			float base_vel = (rc_in > 0 ? 1.0f : -1.0f) * input_ratio;
			
			// 计算当前位置到边界的距离
			float dist_to_max = MAX_POS - current_pos;
			float dist_to_min = current_pos - MIN_POS;
			
			// 计算减速系数（1.0表示无减速，0.0表示完全停止）
			float decel_factor = 1.0f;
			
			// 向上运动接近上限
			if(base_vel > 0 && dist_to_max < decel_range) {
				// 使用S型曲线平滑减速 (sigmoid函数变体)
				float x = (dist_to_max / decel_range) * 2.0f - 1.0f;
				decel_factor = 1.0f / (1.0f + expf(-5.0f * x));
			}
			// 向下运动接近下限
			else if(base_vel < 0 && dist_to_min < decel_range) {
				// 使用S型曲线平滑减速
				float x = (dist_to_min / decel_range) * 2.0f - 1.0f;
				decel_factor = 1.0f / (1.0f + expf(-5.0f * x));
			}
			
			// 应用减速系数
			vel_target = base_vel * decel_factor;
		}
		
		// 使用PID计算扭矩输出
		motor->kp = 0;
		motor->kd = 0;
		motor->send.tor = PID_calc(&speed_pid, motor->recv.vel, vel_target);
//	}
//	else 
//	{
//		motor->send.pos = motor->recv.pos;
//		motor->kp = 1;
//		motor->kd = 0.05;
//	}
    // 发送控制指令并接收反馈
    return mit_ctrl(hcan, motor);
}


