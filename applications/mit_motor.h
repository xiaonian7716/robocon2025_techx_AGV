#ifndef AK60_H
#define AK60_H

#include "main.h"


#define P_MIN -12.5f
#define P_MAX 12.5f
#define V_MIN -20.5f
#define V_MAX 20.5f
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f 
#define KD_MAX 5.0f
#define T_MIN -9.0f
#define T_MAX 9.0f

#define TOR_MAX 4.0f

typedef enum
{
    motor_enable = 1,
    motor_set_zero,
    motor_setup,
    motor_cal,
    motor_enc,
    motor_disable,
    motor_recv,
}mit_mode_e;

typedef struct 
{
	float pos;
	float vel;
	float tor;
	
}mit_data;

typedef struct
{
	uint8_t id;
	mit_data send;
	mit_data recv;
	float kp;
    float kd;
	uint8_t Init_Flag;
	float InitPos;
}mit_motor;

extern mit_motor* ak60;
extern float Pos_get ;
void mit_init(mit_motor* motor,uint8_t id);
void mit_mode(uint16_t id,uint8_t mode,CAN_HandleTypeDef* hcan);
HAL_StatusTypeDef mit_ctrl(CAN_HandleTypeDef* hcan, mit_motor* motor);
void mit_recv_data(CAN_HandleTypeDef* hcan,mit_motor *recv_data);

#endif
