#include "uart_comm.h"
RECEIVE_DATA Receive_Data;

unsigned char comm_rxbuf[RECEIVE_DATA_SIZE]; //接收上位机数组
void Rx_Data_init()
{
		HAL_UARTEx_ReceiveToIdle_DMA(&huart1, comm_rxbuf, RECEIVE_DATA_SIZE);
}


/**************************************************************************
函数功能：将上位机发过来的高8位和低8位数据整合成一个short型数据后，再做单位还原换算
入口参数：高8位，低8位
返回  值：机器人X/Y/Z轴的目标速度
**************************************************************************/
float XYZ_Target_Speed_transition(uint8_t High,uint8_t Low)
{
	//数据转换的中间变量
	short transition; 
	
	//将高8位和低8位整合成一个16位的short型数据
	transition=((High<<8)+Low); 
	return 
		transition/1000+(transition%1000)*0.001; //单位转换, mm/s->m/s						
}

/**************************************************************************
函数功能：将上位机发过来的高8位和低8位数据整合成一个short型数据后，再做单位还原换算
入口参数：高8位，低8位
返回  值：发射机构的pitch和电机速度
**************************************************************************/
float Shoot_transition(uint8_t High,uint8_t Low)
{
	//数据转换的中间变量
	short transition; 
	
	//将高8位和低8位整合成一个16位的short型数据
	transition=((High<<8)+Low); 
	return transition	;		
}

void Process_Received_Data(void) 
{
		Receive_Data.Control_Str.X_speed = XYZ_Target_Speed_transition(comm_rxbuf[1],comm_rxbuf[2]);
		Receive_Data.Control_Str.Y_speed = XYZ_Target_Speed_transition(comm_rxbuf[3],comm_rxbuf[4]);
		Receive_Data.Control_Str.Z_speed = XYZ_Target_Speed_transition(comm_rxbuf[5],comm_rxbuf[6]);
		Receive_Data.Control_Str.Shoot_Pitch = Shoot_transition(comm_rxbuf[7],comm_rxbuf[8]);
		Receive_Data.Control_Str.Shoot_Pitch = Shoot_transition(comm_rxbuf[9],comm_rxbuf[10]);
		
}


//这个是异或校验位，可以暂时不需要
///**************************************************************************
//函数功能：计算要接收的数据校验结果
//入口参数：Count_Number：校验的前几位数；
//返回  值：校验结果
//**************************************************************************/
//uint8_t Check_Sum(unsigned char Count_Number)
//{
//	unsigned char check_sum=0,k;
//	
//	//对接收到的数据进行校验
//	for(k=0;k<Count_Number;k++)
//	{
//		check_sum=check_sum^buffer[k];
//	}
//	return check_sum;
//}

