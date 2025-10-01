#ifndef UART_COMM_H
#define UART_COMM_H

#include "main.h"

#define FRAME_HEADER      0X8B  //帧头
#define FRAME_TAIL        0X8D  //帧尾
#define RECEIVE_DATA_SIZE 12		//接收字节数
extern unsigned char comm_rxbuf[RECEIVE_DATA_SIZE]; //接收上位机数组

typedef struct  
{
	struct 
	{
		unsigned char Frame_Header; //1 bytes //1个字节
		float X_speed;	            //4 bytes //4个字节
		float Y_speed;              //4 bytes //4个字节
		float Z_speed;              //4 bytes //4个字节
		float Shoot_Pitch;          //4 bytes //4个字节
		float Shoot_motor_speed;    //4 bytes //4个字节
		unsigned char Frame_Tail;   //1 bytes //1个字节
	}Control_Str;
}RECEIVE_DATA;

extern RECEIVE_DATA Receive_Data; //底盘任务和发射任务可调用这个获取对应的数据

extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart1_tx;

//声明函数
extern void Process_Received_Data(void) ;

#endif

