#ifndef STATE_REMOTE_H
#define STATE_REMOTE_H
#include "main.h"
#include "remote_control.h"


// 模式枚举定义
//SWA
// typedef enum {
//     MODE_NONE,                // 默认状态
//     MODE_LAUNCH,              // 发射模式
//     MODE_ARM                  // 机械臂模式
// } ControlMode;
typedef enum {
    MODE_NONE,
    SHOOT_STATUS,              // 发射状态(即夹爪朝前)
    SLAP_STATUS                 // 拍球状态
} ShootStatus;


//SWB
typedef enum {
    OPERATE_NONE,             // 默认状态
    OPERATE_AUTO,             // 自动模式
    OPERATE_MANUAL1,          // 手动模式1
    OPERATE_MANUAL2           // 手动模式2
} OperateMode;

//SWC
typedef enum {
    FUNCTION_NONE,            // 默认状态
		
		//发射自动
    FUNCTION_AIM_ON,          // 开启瞄准
    FUNCTION_AIM_OFF,         // 关闭瞄准
		//机械臂自动
		FUNCTION_ARM_AUTO1,       // 机械臂自动1
    FUNCTION_ARM_AUTO2,       // 机械臂自动2
	
    FUNCTION_STATIONARY,      // 底盘不动
		
		//发射和机械臂的手动
    FUNCTION_MANUAL1_OP1,     // 手动1操作1
    FUNCTION_MANUAL1_OP2,			// 手动1操作2
    FUNCTION_MANUAL1_OP3,			// 手动1操作3
	
    FUNCTION_MANUAL2_OP1,			// 手动2操作1
    FUNCTION_MANUAL2_OP2,			// 手动2操作2
    FUNCTION_MANUAL2_OP3			// 手动2操作3

} FunctionMode;

//SWD
typedef enum {
    CONTROL_DISABLE,          // 关闭控制
    CONTROL_ENABLE            // 开启控制
} ControlState;

// 系统状态结构体
typedef struct {
    ControlState   shoot_status;
    OperateMode    operate_mode;
    FunctionMode   function_mode;
    ControlState   claw_status;
} SystemState;

// 全局状态实例声明
extern SystemState g_system_state;

// 状态机函数声明
extern void state_machine_init(void);
extern void state_machine_update(void);

#endif

