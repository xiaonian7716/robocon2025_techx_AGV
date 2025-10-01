#ifndef SHOOT_TASK_H
#define SHOOT_TASK_H
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "task.h"
#include "timers.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"
#include "main.h"
#include "remote_control.h"
#include "DjiMotor.h"
#include "pid.h"
#include "state_remote.h"
#include "tim.h"
#include "unitree_motor_control.h"
//电机初始化值
#define PWM_Init_low 1000
#define PWM_Init_high 2000
#define PWM_Init_medium 1500

//电机转速
#define MIN_PWM 1000  // 最小脉宽（单位：微秒）
#define Middle_PWM 1500  // 中值脉宽
#define MAX_PWM 2290  // 最大脉宽

// 定义6种转速对应的PWM值
#define SPEED_LEVELS 6

typedef struct {
    uint16_t auto_speed_pwm;     // 自动模式PWM值
    uint16_t manual1_pwm[3];     // 手动1模式的3档PWM值
    uint16_t manual2_pwm[3];     // 手动2模式的3档PWM值
} SHOOT_DATA;

extern SHOOT_DATA shoot_data;    // 全局实例声明

extern void Shoot_Task(void *argument);
extern void Shoot_motor_init(void);
void AT4130Motor_Manual_launch(void);
void Shoot_Manual_start(void);
void Pitch_init(UNITREE_MOTOR_send *unitree_motor_init);
extern UNITREE_MOTOR_send UNITREE_motor_s;
extern UNITREE_MOTOR_recv UNITREE_motor_r;
void Pitch_auto(UNITREE_MOTOR_recv *unitree_r,Jetson_data *Jetson_r);
void AT4130_Motor_Auto(Jetson_data *Jetson_r);

#endif


