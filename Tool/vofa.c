#include "vofa.h"
#include <stdio.h>

float vofa_send_data[SEND_SIZE] = {0}; 
// 定义足够大的字符STR_BUF_SIZE,数组用于存储格式化后的字符串（根据数据量调整大小）
char send_str[STR_BUF_SIZE] = {0}; 

void Send_vofa(void)
{			
    // 按照 FireWater 格式构建字符串："ch0,ch1,ch2,ch3\n"
    sprintf(send_str, "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n", 
            vofa_send_data[0], 
            vofa_send_data[1], 
            vofa_send_data[2], 
            vofa_send_data[3],
			vofa_send_data[4], 
            vofa_send_data[5], 
            vofa_send_data[6], 
            vofa_send_data[7]);
   
    HAL_UART_Transmit_DMA(&huart6, (uint8_t *)send_str, strlen(send_str));
}

