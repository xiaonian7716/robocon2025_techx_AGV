/**
	*****************************************
	* @file DjiMotor.c
	* @author baicai
	* @brief DJI电机
	* @version 1.1
	* @date 2025-05-19
	* 
	* @copyright Copyright (c) 2025
	*
	******************************************
 **/	

#include "DjiMotor.h"

// 声明全局CAN句柄
CAN_HandleTypeDef* kMotorCan1 = &hcan1;  // CAN1
CAN_HandleTypeDef* kMotorCan2 = &hcan2;  // CAN2

/**********************************初始化电机************************************************/
uint8_t kCan1MotorCount = 8;  // 实际使用的电机数量
uint8_t kCan2MotorCount = 0;  // 实际使用的电机数量

// CAN1电机对象
DjiMotor can1motor_201;  // ID 0x201
DjiMotor can1motor_202;  // ID 0x202
DjiMotor can1motor_203;  // ID 0x203
DjiMotor can1motor_204;  // ID 0x204
DjiMotor can1motor_205;  // ID 0x205
DjiMotor can1motor_206;  // ID 0x206
DjiMotor can1motor_207;  // ID 0x207
DjiMotor can1motor_208;  // ID 0x208

// CAN2电机对象
//DjiMotor can2motor_201;  // ID 0x201
//DjiMotor can2motor_202;  // ID 0x202
//DjiMotor can2motor_203;  // ID 0x203
//DjiMotor can2motor_204;  // ID 0x204
//DjiMotor can2motor_205;  // ID 0x205
//DjiMotor can2motor_206;  // ID 0x206
//DjiMotor can2motor_207;  // ID 0x207
//DjiMotor can2motor_208;  // ID 0x208

// CAN1电机指针数组
DjiMotor* dji_can1_motor_list[8] = {
	
    &can1motor_201, &can1motor_202, &can1motor_203, &can1motor_204,
//	NULL,NULL,NULL,NULL
    &can1motor_205, &can1motor_206, &can1motor_207, &can1motor_208
};

// CAN2电机指针数组
DjiMotor* dji_can2_motor_list[8] = {
    NULL, NULL, NULL, NULL, 
//		&can2motor_202, &can2motor_203, &can2motor_204,
		NULL, NULL, NULL, NULL
//    &can2motor_205, &can2motor_206, &can2motor_207, &can2motor_208
	
};



/**
 * @brief 初始化所有电机
 */
void DjiMotor_InitAll(void) {
    // 初始化CAN1电机
    DjiMotorInit(&can1motor_201, 0x201, 1);
    DjiMotorInit(&can1motor_202, 0x202, 1);
    DjiMotorInit(&can1motor_203, 0x203, 1);
    DjiMotorInit(&can1motor_204, 0x204, 1);
    DjiMotorInit(&can1motor_205, 0x205, 1);
    DjiMotorInit(&can1motor_206, 0x206, 1);
    DjiMotorInit(&can1motor_207, 0x207, 1);
    DjiMotorInit(&can1motor_208, 0x208, 1);

    // 初始化CAN2电机
//    DjiMotorInit(&can2motor_201, 0x201, 2);
//    DjiMotorInit(&can2motor_202, 0x202, 2);
//    DjiMotorInit(&can2motor_203, 0x203, 2);
//    DjiMotorInit(&can2motor_204, 0x204, 2);

//		未使用
//    DjiMotorInit(&can2motor_205, 0x205, 2);
//    DjiMotorInit(&can2motor_206, 0x206, 2);
//    DjiMotorInit(&can2motor_207, 0x207, 2);
//    DjiMotorInit(&can2motor_208, 0x208, 2);


}

/**********************************初始化电机************************************************/



/**
 * @brief 处理CAN消息的通用函数
 * @param hcan CAN句柄
 * @param motor_list 电机列表
 */
void ProcessCANMessage(CAN_HandleTypeDef* hcan, DjiMotor* motor_list[]) {
    CAN_RxHeaderTypeDef rx_header;
    uint8_t buf[8] = {0};

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, buf) != HAL_OK) {
        // 错误处理
        return;
    }
		if(hcan == kMotorCan1){
    // 遍历电机列表，查找匹配的接收ID
    for (uint8_t i = 0; i < kCan1MotorCount; i++) {//88888
        if (motor_list[i] != NULL && rx_header.StdId == motor_list[i]->recv_id) {
            DataUpdate(motor_list[i], buf);  // 更新对应ID的电机数据
            motor_list[i]->is_reply = 1;     // 置位应答标志位
            break;  // 找到匹配的电机后退出循环
        }
    }
	}
//		if(hcan == kMotorCan2){
//    // 遍历电机列表，查找匹配的接收ID
//    for (uint8_t i = 0; i < kCan2MotorCount; i++) {
//        if (motor_list[i] != NULL && rx_header.StdId == motor_list[i]->recv_id) {
//            DataUpdate(motor_list[i], buf);  // 更新对应ID的电机数据
//            motor_list[i]->is_reply = 1;     // 置位应答标志位
//            break;  // 找到匹配的电机后退出循环
//        }
//    }
//	}
}


/**
 * @brief 初始化单个电机
 * @param motor 电机结构体指针
 * @param recv_id 接收ID
 * @param can CAN总线标识，1表示CAN1，2表示CAN2
 */
void DjiMotorInit(DjiMotor *motor, uint32_t recv_id, uint8_t can) {
    motor->can = can;
    motor->recv_id = recv_id;
    motor->encoder_value = 0;
    motor->encoder_value_prev = 0;
    motor->encoder_integral = 0;
    motor->actual_rpm = 0;
    motor->actual_current = 0;
    motor->temperature = 0;
    motor->input = 0;
    motor->is_enable = 0;
    motor->is_reply = 0;
    motor->is_first_recv_done = 0;
}


/**
 * @brief 编码器实际改变值计算
 * @param motor 电机结构体指针
 * @return 返回编码器实际改变值
 */
int16_t IntegralErrorCompute(DjiMotor *motor) {
    int16_t res1 = 0, res2 = 0;
    if (motor->encoder_value - motor->encoder_value_prev > 0) {
        res1 = motor->encoder_value - motor->encoder_value_prev - 8192;
        res2 = motor->encoder_value - motor->encoder_value_prev;
        motor->encoder_value_prev = motor->encoder_value;  // 更新上一次值
        if (abs(res1) < abs(res2)) {
            return res1;
        } else {
            return res2;
        }
    } else {
        res1 = motor->encoder_value - motor->encoder_value_prev + 8192;
        res2 = motor->encoder_value - motor->encoder_value_prev;
        motor->encoder_value_prev = motor->encoder_value;  // 更新上一次值
        if (abs(res1) < abs(res2)) {
            return res1;
        } else {
            return res2;
        }
    }
}


/**
 * @brief 电机数据更新
 * @param motor 电机结构体指针
 * @param buf 接收到的CAN数据缓冲区
 */
void DataUpdate(DjiMotor *motor, const uint8_t *buf) {
    motor->encoder_value = buf[0] << 8 | buf[1];
    motor->actual_rpm = (int16_t)buf[2] << 8 | buf[3];
    motor->actual_current = (int16_t)buf[4] << 8 | buf[5];
    motor->temperature = buf[6];
    if (motor->is_first_recv_done == 0) {
        motor->encoder_value_prev = motor->encoder_value;
        motor->is_first_recv_done = 1;
    } else {
        motor->encoder_integral += IntegralErrorCompute(motor);
    }
}

/**
 * @brief 基于目标值的编码器误差计算
 * @param motor 电机结构体指针
 * @param target 目标值
 * @param direction 方向类型
 * @return 返回编码器误差值
 */
int32_t AbsoluteErrorCompute(const DjiMotor *motor, uint16_t target, DirectionType direction) {
    int32_t small_value = 0;
    int32_t big_value = 0;
    
    switch (direction) {
        case kBoth:  // 两边都能转
            if (target < motor->encoder_value) {
                small_value = target;
                big_value = motor->encoder_value;
            } else {
                small_value = motor->encoder_value;
                big_value = target;
            }

            if (big_value - small_value < 8192 - abs(small_value - big_value)) {
                return (target < motor->encoder_value) ? -(big_value - small_value) : (big_value - small_value);
            } else {
                return (target < motor->encoder_value) ? (8192 - abs(small_value - big_value)) : -(8192 - abs(small_value - big_value));
            }
            break;

        case kCW:  // 顺时针转
            if (target < motor->encoder_value) {
                return 8192 - abs(target - motor->encoder_value);
            } else {
                return motor->encoder_value - target;
            }
            break;

        case kCCW:  // 逆时针转
            if (target < motor->encoder_value) {
                return -(motor->encoder_value - target);
            } else {
                return -(8192 - abs(target - motor->encoder_value));
            }
            break;

        default:
            break;
    }
    return 0; // 默认返回0
}


/**
 * @brief 电机数据发送
 */
void DjiMotorSend(void) {
    static uint8_t can1_motor_tx_buf[2][8] = {0};
    static uint8_t can2_motor_tx_buf[2][8] = {0};
	uint32_t tx_mailbox;  // 用于接收实际使用的邮箱号
    
    // 清空缓冲区
    memset(can1_motor_tx_buf, 0, sizeof(can1_motor_tx_buf));
    memset(can2_motor_tx_buf, 0, sizeof(can2_motor_tx_buf));

    // 处理CAN1电机数据
    for (uint8_t i = 0; i < kCan1MotorCount; i++) {
        if (dji_can1_motor_list[i] == NULL) continue;

        DjiMotor* m = dji_can1_motor_list[i];
        uint16_t input_val = m->is_enable ? m->input : 0;

        switch (m->recv_id) {
            case 0x201:
                can1_motor_tx_buf[0][0] = (input_val >> 8) & 0xFF;
                can1_motor_tx_buf[0][1] = input_val & 0xFF;
                break;
            case 0x202:
                can1_motor_tx_buf[0][2] = (input_val >> 8) & 0xFF;
                can1_motor_tx_buf[0][3] = input_val & 0xFF;
                break;
            case 0x203:
                can1_motor_tx_buf[0][4] = (input_val >> 8) & 0xFF;
                can1_motor_tx_buf[0][5] = input_val & 0xFF;
                break;
            case 0x204:
                can1_motor_tx_buf[0][6] = (input_val >> 8) & 0xFF;
                can1_motor_tx_buf[0][7] = input_val & 0xFF;
                break;
            case 0x205:
                can1_motor_tx_buf[1][0] = (input_val >> 8) & 0xFF;
                can1_motor_tx_buf[1][1] = input_val & 0xFF;
                break;
            case 0x206:
                can1_motor_tx_buf[1][2] = (input_val >> 8) & 0xFF;
                can1_motor_tx_buf[1][3] = input_val & 0xFF;
                break;
            case 0x207:
                can1_motor_tx_buf[1][4] = (input_val >> 8) & 0xFF;
                can1_motor_tx_buf[1][5] = input_val & 0xFF;
                break;
            case 0x208:
                can1_motor_tx_buf[1][6] = (input_val >> 8) & 0xFF;
                can1_motor_tx_buf[1][7] = input_val & 0xFF;
                break;
            default:
                break;
        }
    }

    // 处理CAN2电机数据
//    for (uint8_t i = 0; i < kCan2MotorCount; i++) {
//        if (dji_can2_motor_list[i] == NULL) continue;

//        DjiMotor* m = dji_can2_motor_list[i];
//        uint16_t input_val = m->is_enable ? m->input : 0;

//        switch (m->recv_id) {
//            case 0x201:
//                can2_motor_tx_buf[0][0] = (input_val >> 8) & 0xFF;
//                can2_motor_tx_buf[0][1] = input_val & 0xFF;
//                break;
//            case 0x202:
//                can2_motor_tx_buf[0][2] = (input_val >> 8) & 0xFF;
//                can2_motor_tx_buf[0][3] = input_val & 0xFF;
//                break;
//            case 0x203:
//                can2_motor_tx_buf[0][4] = (input_val >> 8) & 0xFF;
//                can2_motor_tx_buf[0][5] = input_val & 0xFF;
//                break;
//            case 0x204:
//                can2_motor_tx_buf[0][6] = (input_val >> 8) & 0xFF;
//                can2_motor_tx_buf[0][7] = input_val & 0xFF;
//                break;
//            case 0x205:
//                can2_motor_tx_buf[1][0] = (input_val >> 8) & 0xFF;
//                can2_motor_tx_buf[1][1] = input_val & 0xFF;
//                break;
//            case 0x206:
//                can2_motor_tx_buf[1][2] = (input_val >> 8) & 0xFF;
//                can2_motor_tx_buf[1][3] = input_val & 0xFF;
//                break;
//            case 0x207:
//                can2_motor_tx_buf[1][4] = (input_val >> 8) & 0xFF;
//                can2_motor_tx_buf[1][5] = input_val & 0xFF;
//                break;
//            case 0x208:
//                can2_motor_tx_buf[1][6] = (input_val >> 8) & 0xFF;
//                can2_motor_tx_buf[1][7] = input_val & 0xFF;
//                break;
//            default:
//                break;
//        }
//    }

    // 发送CAN1消息
    CAN_TxHeaderTypeDef can1_tx_header[2] = {0};
    can1_tx_header[0].StdId = 0x200;
    can1_tx_header[0].ExtId = 0;
    can1_tx_header[0].IDE = CAN_ID_STD;
    can1_tx_header[0].RTR = CAN_RTR_DATA;
    can1_tx_header[0].DLC = 8;
    can1_tx_header[0].TransmitGlobalTime = DISABLE;

    can1_tx_header[1].StdId = 0x1FF;
    can1_tx_header[1].ExtId = 0;
    can1_tx_header[1].IDE = CAN_ID_STD;
    can1_tx_header[1].RTR = CAN_RTR_DATA;
    can1_tx_header[1].DLC = 8;
    can1_tx_header[1].TransmitGlobalTime = DISABLE;

    HAL_CAN_AddTxMessage(kMotorCan1, &can1_tx_header[0], can1_motor_tx_buf[0], &tx_mailbox);
    HAL_CAN_AddTxMessage(kMotorCan1, &can1_tx_header[1], can1_motor_tx_buf[1], &tx_mailbox);

//    // 发送CAN2消息
//    CAN_TxHeaderTypeDef can2_tx_header[2] = {0};
//    can2_tx_header[0].StdId = 0x1FE;
//    can2_tx_header[0].ExtId = 0;
//    can2_tx_header[0].IDE = CAN_ID_STD;
//    can2_tx_header[0].RTR = CAN_RTR_DATA;
//    can2_tx_header[0].DLC = 8;
//    can2_tx_header[0].TransmitGlobalTime = DISABLE;
//		
//    can2_tx_header[1].StdId = 0x1FF;  
//    can2_tx_header[1].ExtId = 0;
//    can2_tx_header[1].IDE = CAN_ID_STD;
//    can2_tx_header[1].RTR = CAN_RTR_DATA;
//    can2_tx_header[1].DLC = 8;
//    can2_tx_header[1].TransmitGlobalTime = DISABLE;

//    HAL_CAN_AddTxMessage(kMotorCan2, &can2_tx_header[0], can2_motor_tx_buf[0], &tx_mailbox);
//	HAL_CAN_AddTxMessage(kMotorCan2, &can2_tx_header[1], can2_motor_tx_buf[1], &tx_mailbox);
}


/**
 * @brief 编码器值转角度值
 * @param encoder_value 编码器值
 * @return 返回对应的角度值
 */
float EncoderToAngle(uint16_t encoder_value) {
    return ((float)encoder_value / 8192) * 360.0f;
}


/**
 * @brief 计算角度差
 * @param encoder_value 当前编码器值
 * @param initial_value 初始编码器值
 * @return 返回角度差
 */
float CalculateTheta(uint16_t encoder_value, uint16_t initial_value) {
    float current_angle = EncoderToAngle(encoder_value);
    float initial_angle = EncoderToAngle(initial_value);

    float theta = current_angle - initial_angle;

    if (theta < 0) {
        theta += 360.0f;
    } else if (theta >= 360.0f) {
        theta -= 360.0f;
    }

    return theta;
}


