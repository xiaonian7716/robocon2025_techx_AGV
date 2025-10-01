/**
	*****************************************
	* @file state_remote.c
	* @author Chensy
	* @brief 状态机
	* @version 1.0
	* @date 2025-03-02
	* 
	* @copyright Copyright (c) 2025
	*
	******************************************
 **/	
#include "state_remote.h"

// 全局状态实例定义
SystemState g_system_state;

/**
 * @brief 状态机初始化
 * @details 将系统状态初始化为默认值，确保系统从已知状态开始运行
 */
void state_machine_init(void) {
    g_system_state.shoot_status = CONTROL_DISABLE;    // 初始化控制模式为默认状态
    g_system_state.operate_mode = OPERATE_NONE; // 初始化操作模式为默认状态
    g_system_state.function_mode = FUNCTION_NONE; // 初始化功能模式为默认状态
    g_system_state.claw_status = CONTROL_DISABLE; // 初始化控制状态为关闭控制
}

/**
 * @brief 状态机主循环
 * @details 根据遥控器输入更新系统状态，实现模式和功能的切换
 */
void state_machine_update(void) {
    const remoter_t *rc = get_remote_control_point(); // 获取遥控器控制点

    // 模式选择（SWA）
    if (rc->joy.SWA == 240) {
        g_system_state.shoot_status = CONTROL_DISABLE ; // 如果SWA按键值为240，切换到发射模式
    } else if (rc->joy.SWA == 1807) {
        g_system_state.shoot_status = CONTROL_ENABLE; // 如果SWA按键值为1807，切换到机械臂模式
    } 
//	else {
//        g_system_state.shoot_status = MODE_NONE; // 否则，切换到默认状态
//    }

    // 操作模式选择（SWB）
    if (rc->joy.SWB == 240) {
        g_system_state.operate_mode = OPERATE_AUTO; // 如果SWB按键值为240，切换到自动模式
    } else if (rc->joy.SWB == 1024) {
        g_system_state.operate_mode = OPERATE_MANUAL1; // 如果SWB按键值为1024，切换到手动模式1
    } else if (rc->joy.SWB == 1807) {
        g_system_state.operate_mode = OPERATE_MANUAL2; // 如果SWB按键值为1807，切换到手动模式2
    }

    // 功能选择（SWC）
    // 如果控制模式为发射模式	
    if (g_system_state.operate_mode == OPERATE_AUTO) {
        // 如果操作模式为自动模式
        if (rc->joy.SWC == 240) {
            g_system_state.function_mode = FUNCTION_AIM_ON; // 开启瞄准
        } else if (rc->joy.SWC == 1024) {
            g_system_state.function_mode = FUNCTION_AIM_OFF; // 关闭瞄准
        } else if (rc->joy.SWC == 1807) {
            g_system_state.function_mode = FUNCTION_STATIONARY; // 底盘不动
        }
    } else if (g_system_state.operate_mode == OPERATE_MANUAL1){
        // 如果操作模式为手动模式1
        if (rc->joy.SWC == 240) {
            g_system_state.function_mode = FUNCTION_MANUAL1_OP1; // 手动1操作1
        } else if (rc->joy.SWC == 1024) {
            g_system_state.function_mode = FUNCTION_MANUAL1_OP2; // 手动1操作2
        } else if (rc->joy.SWC == 1807) {
            g_system_state.function_mode = FUNCTION_MANUAL1_OP3; // 手动1操作3
        }
    } else if (g_system_state.operate_mode == OPERATE_MANUAL2){
        // 如果操作模式为手动模式2
        if (rc->joy.SWC == 240) {
            g_system_state.function_mode = FUNCTION_MANUAL2_OP1; // 手动2操作1
        } else if (rc->joy.SWC == 1024) {
            g_system_state.function_mode = FUNCTION_MANUAL2_OP2; // 手动2操作2
        } else if (rc->joy.SWC == 1807) {
            g_system_state.function_mode = FUNCTION_MANUAL2_OP3; // 手动2操作3
        }
    }

    // 控制选择（SWD）
    if (rc->joy.SWD == 240) {
        g_system_state.claw_status = CONTROL_DISABLE; // 如果SWD为240，开启控制
    } else if (rc->joy.SWD == 1807) {
        g_system_state.claw_status = CONTROL_ENABLE ; // 如果SWD为1807，关闭控制
    }
}

