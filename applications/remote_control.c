/**
	*****************************************
	* @file remote_control.c
	* @author Chensy
	* @brief  遥控器处理，遥控器是通过SBUS的协议传输，利用DMA传输方式
	*					节约CPU资源，利用串口空闲中断来拉起处理函数，同时提供一
	*					些掉线重启DMA，串口的方式保证热插拔的稳定性。
	*					该任务是通过串口中断启动，不是freeRTOS任务。
	* @version 1.0
	* @date 2025-03-02
	* 
	* @copyright Copyright (c) 2025
	*
	******************************************
 **/	
#include "remote_control.h"

#include "main.h"


extern UART_HandleTypeDef huart3;
extern DMA_HandleTypeDef hdma_usart3_rx;

/**
  * @brief          remote control protocol resolution
  * @param[in]      sbus_buf: raw data point
  * @param[out]     rc_ctrl: remote control data struct point
  * @retval         none
  */
/**
  * @brief          遥控器协议解析
  * @param[in]      sbus_buf: 原生数据指针
  * @param[out]     rc_ctrl: 遥控器数据指
  * @retval         none
  */
static void sbus_to_rc(volatile const uint8_t *sbus_buf, remoter_t *remote);

//remote control data 
//遥控器控制变量
remoter_t remote;



//receive data, 18 bytes one frame, but set 36 bytes 
//接收原始数据，为25个字节，给了50个字节长度，防止DMA传输越界
static uint8_t sbus_rx_buf[2][SBUS_RX_BUF_NUM];

/**
  * @brief          remote control init
  * @param[in]      none
  * @retval         none
  */
/**
  * @brief          遥控器初始化
  * @param[in]      none
  * @retval         none
  */
void remote_control_init(void)
{
    RC_init(sbus_rx_buf[0], sbus_rx_buf[1], SBUS_RX_BUF_NUM);
}
/**
  * @brief          get remote control data point
  * @param[in]      none
  * @retval         remote control data point
  */
/**
  * @brief          获取遥控器数据指针
  * @param[in]      none
  * @retval         遥控器数据指针
  */
remoter_t *get_remote_control_point(void)
{
    return &remote;
}



//串口中断
void USART3_IRQHandler(void)
{
    if(huart3.Instance->SR & UART_FLAG_RXNE)//接收到数据
    {
        __HAL_UART_CLEAR_PEFLAG(&huart3);
    }
    else if(USART3->SR & UART_FLAG_IDLE)
    {
        static uint16_t this_time_rx_len = 0;

        __HAL_UART_CLEAR_PEFLAG(&huart3);

        if ((hdma_usart3_rx.Instance->CR & DMA_SxCR_CT) == RESET)
        {
            /* Current memory buffer used is Memory 0 */
    
            //disable DMA
            //失效DMA
            __HAL_DMA_DISABLE(&hdma_usart3_rx);

            //get receive data length, length = set_data_length - remain_length
            //获取接收数据长度,长度 = 设定长度 - 剩余长度
            this_time_rx_len = SBUS_RX_BUF_NUM - hdma_usart3_rx.Instance->NDTR;

            //reset set_data_lenght
            //重新设定数据长度
            hdma_usart3_rx.Instance->NDTR = SBUS_RX_BUF_NUM;

            //set memory buffer 1
            //设定缓冲区1
            hdma_usart3_rx.Instance->CR |= DMA_SxCR_CT;
            
            //enable DMA
            //使能DMA
            __HAL_DMA_ENABLE(&hdma_usart3_rx);

            if(this_time_rx_len == RC_FRAME_LENGTH)
            {
                sbus_to_rc(sbus_rx_buf[0], &remote);
            }
        }
        else
        {
            /* Current memory buffer used is Memory 1 */
            //disable DMA
            //失效DMA
            __HAL_DMA_DISABLE(&hdma_usart3_rx);

            //get receive data length, length = set_data_length - remain_length
            //获取接收数据长度,长度 = 设定长度 - 剩余长度
            this_time_rx_len = SBUS_RX_BUF_NUM - hdma_usart3_rx.Instance->NDTR;

            //reset set_data_lenght
            //重新设定数据长度
            hdma_usart3_rx.Instance->NDTR = SBUS_RX_BUF_NUM;

            //set memory buffer 0
            //设定缓冲区0
            DMA1_Stream1->CR &= ~(DMA_SxCR_CT);
            
            //enable DMA
            //使能DMA
            __HAL_DMA_ENABLE(&hdma_usart3_rx);

            if(this_time_rx_len == RC_FRAME_LENGTH)
            {
                //处理遥控器数据
                sbus_to_rc(sbus_rx_buf[1], &remote);
            }
        }
    }
}

// 数值转换函数
int convert_value(int x) {
    if (x < 1024) {
        return x - 1024;
    } else if (x == 1024) {
        return 0;
    } else {
        return x - 1024 + 1;
    }
}

/**
  * @brief          remote control protocol resolution
  * @param[in]      sbus_buf: raw data point
  * @param[out]     rc_ctrl: remote control data struct point
  * @retval         none
  */
/**
  * @brief          遥控器协议解析
  * @param[in]      sbus_buf: 原生数据指针
  * @param[out]     rc_ctrl: 遥控器数据指
  * @retval         none
  */
static void sbus_to_rc(volatile const uint8_t *sbus_buf, remoter_t *remote)
{
    if (sbus_buf == NULL || remote == NULL)
    {
        return;
    }

    // 定义通道值数组
    uint16_t channels[6] = {
        ((sbus_buf[1] | sbus_buf[2] << 8) & 0x07FF),    // Channel 1
        ((sbus_buf[2] >> 3 | sbus_buf[3] << 5) & 0x07FF), // Channel 2
        ((sbus_buf[3] >> 6 | sbus_buf[4] << 2 | sbus_buf[5] << 10) & 0x07FF), // Channel 3
        ((sbus_buf[5] >> 1 | sbus_buf[6] << 7) & 0x07FF), // Channel 4

        ((sbus_buf[6] >> 4 | sbus_buf[7] << 4) & 0x07FF), // Channel 5 (a)
        ((sbus_buf[7] >> 7 | sbus_buf[8] << 1 | sbus_buf[9] << 9) & 0x07FF) // Channel 6 (c)    
    };
		

    //把遥控器数据范围转换到 -784~0~784
        // 应用数值转换
    int converted[10];
    for (int i = 0; i < 6; i++) {
        converted[i] = convert_value(channels[i]);
    }

    // 将转换后的值赋值给遥控器数据结构
    remote->rc.ch[0] = converted[0]; // Channel 1
    remote->rc.ch[1] = converted[1]; // Channel 2
    remote->rc.ch[2] = converted[2]; // Channel 3
    remote->rc.ch[3] = converted[3]; // Channel 4

		
    remote->var.a = converted[4]; // Channel 5 (a)
    remote->var.b = converted[5]; // Channel 6 (b)			
		
		//240（上），1024（中），1807（下）
		remote->joy.SWA = ((sbus_buf[9] >> 2 | sbus_buf[10] << 6) & 0x07FF); // Channel 7
		remote->joy.SWB = ((sbus_buf[10] >> 5 | sbus_buf[11] << 3) & 0x07FF);  // Channel 8
		remote->joy.SWC = ((sbus_buf[12] | sbus_buf[13] << 8) & 0x07FF);  // Channel 9
		remote->joy.SWD = ((sbus_buf[13] >> 3 | sbus_buf[14] << 5) & 0x07FF);  // Channel 10

}

