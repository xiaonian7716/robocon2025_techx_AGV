#ifndef DJIMOTOR_H
#define DJIMOTOR_H

#include "bsp_can.h"
#include "call_back.h"
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "can.h"

//电机参数
//M3508电机
#define REDUCTION_RATIO_M3508 19.203208556149f // M3508减速比
#define MAX_RPM_M3508        469.0f       // M3508额定转速(rpm)
#define ENC_RES_M3508        8191.0f      // M3508编码器每圈计数

//M2006电机
#define REDUCTION_RATIO_M2006 36.0f        // M2006减速比
#define ENC_RES_M2006        8191.0f       // M2006编码器每圈计数
#define MAX_RPM_M2006        416.0f        // M2006额定转速(rpm)

//GM6020电机(直驱，无减速比)
#define ENC_RES_GM6020        8191.0f       // GM6020编码器每圈计数
#define MAX_RPM_GM6020        320.0f        // GM6020额定转速(rpm)

// 定义旋转方向类型
typedef enum {
    kBoth,
    kCW,
    kCCW,
} DirectionType;


/**
 * @brief DJI电机结构体，用于存储电机的相关信息和状态
 */
typedef struct {
    uint32_t recv_id;                   // 接收ID
    volatile uint16_t encoder_value;    // 编码器值
    uint16_t encoder_value_prev;        // 上一次的编码器值
    int32_t encoder_integral;           // 编码器值积分
    volatile int16_t actual_rpm;        // 实际转速值
    volatile int16_t actual_current;    // 实际电流值
    volatile uint8_t temperature;       // 温度值
    int16_t input;                      // 电机输入值
    uint8_t is_enable;                  // 电机使能标志位  1使能，0失能
    uint8_t is_reply;                   // 电机应答标志位  1应答，0未应答
    uint8_t is_first_recv_done;         // 第一次接收数据标志位
    uint8_t can;                        // 使用的CAN总线（1或2）
    uint16_t angle_set;			        //舵向角度设定值

} DjiMotor;



/*************************************************************************/
// 声明外部变量
extern CAN_HandleTypeDef* kMotorCan1 ;  // CAN1
extern CAN_HandleTypeDef* kMotorCan2 ;  // CAN2

extern uint8_t kCan1MotorCount;  // 电机数量
extern uint8_t kCan2MotorCount;  // 电机数量


extern DjiMotor* dji_can1_motor_list[8];  // CAN1电机列表
// 声明CAN1电机对象为外部变量
extern DjiMotor can1motor_201;
extern DjiMotor can1motor_202;
extern DjiMotor can1motor_203;
extern DjiMotor can1motor_204;
extern DjiMotor can1motor_205;  // ID 0x205
extern DjiMotor can1motor_206;  // ID 0x206
extern DjiMotor can1motor_207;  // ID 0x207
extern DjiMotor can1motor_208;  // ID 0x208


extern DjiMotor* dji_can2_motor_list[8];  // CAN2电机列表
// 声明CAN2电机对象为外部变量
//extern DjiMotor can2motor_205;
//extern DjiMotor can2motor_206;
//extern DjiMotor can2motor_207;
//extern DjiMotor can2motor_208;


extern fp32 Chassis_angle_Init[4];

/*************************************************************************/


//函数声明
extern void DjiMotorInit(DjiMotor *motor, uint32_t recv_id, uint8_t can);
extern void DjiMotor_InitAll(void);  
extern int16_t IntegralErrorCompute(DjiMotor *motor);
extern void DataUpdate(DjiMotor *motor, const uint8_t *buf);
extern int32_t AbsoluteErrorCompute(const DjiMotor *motor, uint16_t target, DirectionType direction);
extern void DjiMotorSend(void);
extern float CalculateTheta(uint16_t encoder_value, uint16_t initial_value);
void ProcessCANMessage(CAN_HandleTypeDef* hcan, DjiMotor* motor_list[]);

#endif

