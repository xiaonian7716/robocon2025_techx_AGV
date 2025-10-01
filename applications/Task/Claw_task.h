#ifndef Claw_task_H
#define Claw_task_H

#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"
#include "main.h"
#include "remote_control.h"
#include "DjiMotor.h"
#include "pid.h"
#include "stdio.h"
#include "math.h"
#include "stdlib.h"	
#include "state_remote.h"
#include "stdbool.h"
#include "vofa.h"
#include "call_back.h"
#include "mit_motor.h"

#define claw_range 3.2f


extern CAN_HandleTypeDef hcan2;
//夹爪任务
extern void Claw_task(void *argument);
//函数声明
void Claw_motor_init(void) ;
HAL_StatusTypeDef mit_rc_ctrl(CAN_HandleTypeDef* hcan,mit_motor* motor,remoter_t *rc);
void control_claw(void);
HAL_StatusTypeDef mit_rc_ctrl_vel(CAN_HandleTypeDef* hcan, mit_motor* motor, remoter_t *rc);

#endif

