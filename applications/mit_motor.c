/**
 ******************************************************************************
  * @file           : mit_motor.c
  * @brief          : mit协议电机控制程序，目前使用的是AK60
  * @author			: techx电控白菜
  * 已验证
  ******************************************************************************
  * @attention
  * 采用的是mit协议，AK60反馈帧有6位数据,如下
  * 8 bit motor ID
  * 16 bit position, between between P_MIN and P_MAX            (rad)
  * 12 bit velocity, between V_MIN and V_MAX                    (rad/s)
  * 12 bit current, between -I_MAX and I_MAX                    (A)
  * 
  ******************************************************************************** 
 */

#include "mit_motor.h"
#include "can.h"
#include <string.h>

static uint8_t               chassis_can_send_data[8];
static CAN_TxHeaderTypeDef   can1_tx_header;		
static uint8_t               can1_send_data[8];
mit_motor* ak60;

void abs_limitf(float *num, float Limit)
{
    if (*num > Limit)
    {
        *num = Limit;
    }
    else if (*num < -Limit)
    {
        *num = -Limit;
    }
}

float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
	float span = x_max - x_min;	
	float offset = x_min;
	return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}

int float_to_uint(float x, float x_min, float x_max, int bits)
{
	float span = x_max - x_min;	
	float offset = x_min;
	return (int) ((x-offset)*((float)((1<<bits)-1))/span);
}
HAL_StatusTypeDef status = HAL_OK;
uint8_t check= 0;
void mit_init(mit_motor* motor,uint8_t id)
{
	check = 2;
	motor->id = id;
	motor->kp = 0;
	motor->kd = 0;
	motor->Init_Flag = 0;
	motor->send.tor = 0;
	motor->send.pos = 0;
	motor->send.vel = 0;
	check = 3;
}

uint16_t kp_2,kd_2;

void mit_mode(uint16_t id,uint8_t mode,CAN_HandleTypeDef* hcan)
{
    uint8_t tx_msg[8] = {0};
    switch(mode)
    {
        case 1:
            //进入马达模式：
            memcpy(&tx_msg, (uint8_t[]){0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xfc}, 8);

            break;
        case 2:
            //设置零位:
            memcpy(&tx_msg, (uint8_t[]){0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xfe}, 8);

            break;
        case 3:
            //进入设置模式:
            memcpy(&tx_msg, (uint8_t[]){0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xfb}, 8);

            break;
        case 4:
            //进入标定模式:
            memcpy(&tx_msg, (uint8_t[]){0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xfa}, 8);

            break;
        case 5:
            //进入编码器模式(因功能不太实用,目前未开发):
            memcpy(&tx_msg, (uint8_t[]){0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xf9}, 8);

            break;
        case 6:
            //退出当前状态，进入主菜单:
            memcpy(&tx_msg, (uint8_t[]){0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xfd}, 8);

            break;
        case 7:
            //电机收到此消息不进行任何操作。但会回复一帧CAN消息(不适用ak60)
            memcpy(&tx_msg, (uint8_t[]){0xff,0xff,0xff,0xff,0xff,0xff,0xff,0x01}, 8);

            break;

    }
	uint32_t tx_mailbox;  
    CAN_TxHeaderTypeDef tx_header = {0};
    tx_header.StdId = id;
    tx_header.ExtId = 0;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = 8;
    tx_header.TransmitGlobalTime = DISABLE;
	status = HAL_CAN_AddTxMessage(hcan,&tx_header,tx_msg,&tx_mailbox);
	check = 1;
}
	
int count =0 ,count1=0;

HAL_StatusTypeDef mit_ctrl(CAN_HandleTypeDef* hcan, mit_motor* motor)
{
    uint32_t can1_mail_box;
    uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp; 
	abs_limitf(&motor->send.tor, TOR_MAX); 

	pos_tmp = float_to_uint(motor->send.pos, P_MIN, P_MAX, 16);
	vel_tmp = float_to_uint(motor->send.vel, V_MIN, V_MAX, 12);
	kp_tmp = float_to_uint(motor->kp, KP_MIN, KP_MAX, 12);
	kd_tmp = float_to_uint(motor->kd, KD_MIN, KD_MAX, 12);
	tor_tmp = float_to_uint(motor->send.tor, T_MIN, T_MAX, 12);
	kp_2 = kp_tmp;
	kd_2 = kd_tmp;
	
	can1_tx_header.StdId = motor->id;
	can1_tx_header.IDE = CAN_ID_STD;
	can1_tx_header.RTR = CAN_RTR_DATA;
	can1_tx_header.DLC = 0x08;
	can1_send_data[0] = (pos_tmp >> 8);
	can1_send_data[1] = pos_tmp;
	can1_send_data[2] = (vel_tmp >> 4);
	can1_send_data[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8);
	can1_send_data[4] = kp_tmp;
	can1_send_data[5] = (kd_tmp >> 4);
	can1_send_data[6] = ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
	can1_send_data[7] = tor_tmp;

	while(HAL_CAN_GetTxMailboxesFreeLevel(hcan)==0)
	{
		count++;
//		vTaskDelay(0.1);
		if(count>500){
			return HAL_TIMEOUT;
		}
	}
	count1 ++;
       return HAL_CAN_AddTxMessage(hcan, &can1_tx_header, can1_send_data, &can1_mail_box);
    
}
float Pos_get = 0;
uint8_t recv_flag = 0;
	uint8_t rx[8];
void mit_recv_data(CAN_HandleTypeDef* hcan,mit_motor *recv_data)
{
	CAN_RxHeaderTypeDef rxHeader;

	
	HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rxHeader, rx);
	recv_flag = 21;
	if(!(recv_data->id == rx[0]))//获取id
		return ;
	recv_flag = 22;
	uint16_t tmp[3] = {0};
	tmp[0] = rx[1]<<8|rx[2];
	tmp[1] = rx[3]<<4|(rx[4]>>4);
	tmp[2] = (rx[4]&0xF)<<8|rx[5];
	recv_flag = 23;
	recv_data->recv.pos = uint_to_float(tmp[0], P_MIN, P_MAX, 16);
	recv_data->recv.vel = uint_to_float(tmp[1], V_MIN, V_MAX, 12);
	recv_data->recv.tor = uint_to_float(tmp[2], T_MIN, T_MAX, 12);
	if(!(recv_data->Init_Flag))
	{
		recv_flag = 24;
		recv_data->Init_Flag = 1;
		recv_data->InitPos	 = recv_data->recv.pos;
		Pos_get = recv_data->InitPos;
	}
	recv_flag = 25;

}


//void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
//    CAN_RxHeaderTypeDef rxHeader;
//    uint8_t rxData[8];
//    
//    // 读取报文（清空FIFO）
//    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rxHeader, rxData);
//	if(hcan == &hcan1)
//	{
//		//if(rxData[6] == 0xFE) 
//		mit_recv_data(ak60,rxData);
//		
//	}

//}
