/**
	*****************************************
	* @file Shoot_task.c
	* @author Chensy
	* @brief 发射运行任务
	* @version 1.0
	* @date 2025-03-02
	* 
	* @copyright Copyright (c) 2025
	*
	******************************************
 **/	
 
#include "Shoot_task.h"

SHOOT_DATA shoot_data;
remoter_t *shoot_rc;  
#if INCLUDE_uxTaskGetStackHighWaterMark
uint32_t shoot_high_water;
#endif
int test2 = 0;
/**
  * @brief 发射任务（10ms周期）
  * @param argument: 空
  * @retval 无
 **/
void Shoot_Task(void *argument)
{       
		vTaskDelay(5);
    Shoot_motor_init();
		while(1)
		{
			

			if(g_system_state.operate_mode == OPERATE_AUTO){
				test2 = 11;
				Pitch_auto(&UNITREE_motor_r,&Jetson_r);
				test2 = 12;
				if(shoot_flag)
				{
					AT4130_Motor_Auto(&Jetson_r);	
					//Shoot_Manual_start();
				}
			}	
			else if(g_system_state.operate_mode == OPERATE_MANUAL1 || g_system_state.operate_mode == OPERATE_MANUAL2){
					AT4130Motor_Manual_launch();		Shoot_Manual_start();
					unitree_rc_ctrl(GO_motor,&huart1,&UNITREE_motor_s,&UNITREE_motor_r,shoot_rc);      
			}
	
			osDelay(10);
#if INCLUDE_uxTaskGetStackHighWaterMark
        shoot_high_water = uxTaskGetStackHighWaterMark(NULL);
#endif
		}
}


/***
  * @brief 好盈电调、宇树GO1电机、遥控器初始化
  * @param 无
  * @retval 无
 ***/
void Shoot_motor_init(void)
{
			//激活好盈电调
			 HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
     __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1,PWM_Init_low);
			shoot_rc = get_remote_control_point();
			Pitch_init(&UNITREE_motor_s);	
		
			// 手动模式PWM赋值
			// 手动1模式：低→中速
			shoot_data.manual1_pwm[0] = MIN_PWM;
			shoot_data.manual1_pwm[1] = 1300;
			shoot_data.manual1_pwm[2] = 1500;
			// 手动2模式：中→高速
			shoot_data.manual2_pwm[0] = 1650;
			shoot_data.manual2_pwm[1] = 1750;
			shoot_data.manual2_pwm[2] = 1850; 
			osDelay(1000);	
}


/***
  * @brief 手动控制，SWB和SWC直接赋值电机转速
  * @param 无
  * @retval 无
 ***/
//手动模式操作
//看看哪种操作方式合适
//1.SWB和SWC直接赋值电机转速，然后SWD只控制推杆
void AT4130Motor_Manual_launch(void)
{
//																		//				|			手动1 		|
//	static uint16_t speed_pwm[SPEED_LEVELS] = {1000, 1300, 1500,
//																		//				|     手动2			|					
//																						1700, 1870, MAX_PWM};
		if(g_system_state.operate_mode == OPERATE_MANUAL1) {
        switch (g_system_state.function_mode) {
            case FUNCTION_MANUAL1_OP1:
                __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, shoot_data.manual1_pwm[0]);
                break;
            case FUNCTION_MANUAL1_OP2:
                __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, shoot_data.manual1_pwm[1]);
                break;
            case FUNCTION_MANUAL1_OP3:
                __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, shoot_data.manual1_pwm[2]);
                break;
						default:
                break;
        }
    } 
    else if(g_system_state.operate_mode == OPERATE_MANUAL2) {
        switch (g_system_state.function_mode) {
            case FUNCTION_MANUAL2_OP1:
                __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, shoot_data.manual2_pwm[2]); // 最高档
                break;
            case FUNCTION_MANUAL2_OP2:
                __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, shoot_data.manual2_pwm[1]);
                break;
            case FUNCTION_MANUAL2_OP3:
                __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, shoot_data.manual2_pwm[0]); // 最低档
                break;
						default:
                break;
        }
    }
		
}


/***
  * @brief 控制气缸，控制继电器
  * @param 无
  * @retval 无
 ***/
void Shoot_Manual_start(void)
{
		//发射开关
    //双路继电器，一个gpio口输出高低电平，控制气缸推杆
    if(g_system_state.shoot_status == CONTROL_ENABLE){
        HAL_GPIO_WritePin(IN1_GPIO_Port,IN1_Pin,GPIO_PIN_RESET);
		}else if(g_system_state.shoot_status == CONTROL_DISABLE){
        HAL_GPIO_WritePin(IN1_GPIO_Port,IN1_Pin,GPIO_PIN_SET);
    }
}

//2.SWB和SWC是来赋值，然后SWD是启动和关闭电机转动、推杆；
/*
uint16 Speed_PWM=0;
void Manual_launch(void)
{
		if(g_system_state.operate_mode == OPERATE_MANUAL1){
				switch (g_system_state.function_mode)
				{
					case FUNCTION_MANUAL1_OP1:
					Speed_PWM = 1100;		
					break;
					
					case FUNCTION_MANUAL1_OP2:
					Speed_PWM = 1300;
					break;
					
					case FUNCTION_MANUAL1_OP3:
					Speed_PWM = 1500;
					break;
					
					default:
					break;
				}
		
		}	
		else if(g_system_state.operate_mode == OPERATE_MANUAL2){
				switch (g_system_state.function_mode)
				{
					case FUNCTION_MANUAL2_OP1:
					Speed_PWM = 1940;		
					break;
					
					case FUNCTION_MANUAL2_OP2:
					Speed_PWM = 1800;
					break;
					
					case FUNCTION_MANUAL2_OP3:
					Speed_PWM = 1700;
					break;
					
					default:
					break;
				}
		
		}
		
}
void Shoot_Manual_start(void)
{
		//发射开关
		if(g_system_state.control_state == CONTROL_ENABLE){
				//开启电机
				__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, Speed_PWM);
				osDelay(10);
				
		}else if(g_system_state.control_state == CONTROL_DISABLE){
				//关闭电机
				__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 1100);
		}
		
}
*/


/***
	* @brief 宇树电机初始化
	* @param 宇树电机初始化结构体
  * @retval 无
 ***/
void Pitch_init(UNITREE_MOTOR_send *unitree_motor_init)
{
	unitree_motor_init->id=pitch_motor_id;
	unitree_motor_init->K_P=0;
	unitree_motor_init->K_W=0.02;
	unitree_motor_init->mode=go_start;
// unitree_motor_init->Pos=0;
	unitree_motor_init->T=0;
	unitree_motor_init->W1=0;
	unitree_uart_Send_recv(GO_motor,&unitree_huart,unitree_motor_init,&UNITREE_motor_r);
	Init_Pos = UNITREE_motor_r.Pos;
	Min_Pos = Init_Pos;
}


/***
	* @brief 上位机控制宇树GO1电机
	* @param 上位机的数据
  * @retval 无
 ***/
float last_pitch = 0;
void Pitch_auto(UNITREE_MOTOR_recv *unitree_r,Jetson_data *Jetson_r)
{
		//float pitch_now = unitree_r->Pos;
		//float pitch_set = Jetson_r->pitch_angle/55 * pitch_range - pitch_now;//对应关系待重新修改
		float pitch_set = (Jetson_r->pitch_angle/63*pitch_range)+Min_Pos;
		//float yaw_set = Jetson_r->yaw_angle / 80 * 784.0f;                                                                                    
		//float pwm_speed = (Jetson_r->shoot_speed/80*840)+1100;
		unitree_auto_ctrl(GO_motor,&unitree_huart,&UNITREE_motor_s,&UNITREE_motor_r,pitch_set);
			
		
}

int auto_test =0;
/***
	* @brief 上位机控制AT4130电机
	* @param 上位机的数据
  * @retval 无
 ***/
void AT4130_Motor_Auto(Jetson_data *Jetson_r)
{
		if(g_system_state.function_mode == FUNCTION_AIM_ON){
				shoot_data.auto_speed_pwm =	Jetson_r->shoot_speed;
				//shoot_data.auto_speed_pwm = 1000;
		}
		else if(g_system_state.operate_mode == OPERATE_AUTO && g_system_state.function_mode == FUNCTION_AIM_OFF){
				shoot_data.auto_speed_pwm = 1000;
		}	
		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, shoot_data.auto_speed_pwm);
}


/***
  * @brief 遥控器值线性映射PWM
  * @param 遥控器的值
  * @retval 无
 ***/
void remote_ctrol_motor(float rc_input)
{		
		if(rc_input<=0)	rc_input=0;
		float PWM =(rc_input * 1290.0f / 784.0f + 1000);	//	遥控器：0~784对应PWM：1000-2290
		
		//float PWM = (rc_input + 784) * (2290 - 1000) / (784 - (-784)) + 1000;	//	遥控器：-784~784对应PWM：1000-2290	
		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, PWM);
}


/***
  * @brief 发射调参，向vofa发送数据
  * @param 无
  * @retval 无
 ***/
void vofa_shoot_data(void)
{
		

}
