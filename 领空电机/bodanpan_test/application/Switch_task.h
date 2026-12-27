#ifndef _SWITCH_TASK
#define _SWITCH_TASK

#include "configs.h"

//粗调参数
#define PITCH_UP_SPEED_KP 1.45f
#define PITCH_UP_SPEED_KI 0.0f
#define PITCH_UP_SPEED_KD 0.001f
#define PITCH_UP_SPEED_MAX_OUT 10.0f
#define PITCH_UP_SPEED_MAX_IOUT 2.0f
//原参数
//#define PITCH_UP_SPEED_KP 1.25f
//#define PITCH_UP_SPEED_KI 0.0f
//#define PITCH_UP_SPEED_KD 0.0f
//#define PITCH_UP_SPEED_MAX_OUT 5.0f
//#define PITCH_UP_SPEED_MAX_IOUT 2.0f

//粗调参数
#define PITCH_UP_POS_KP -55.0f
#define PITCH_UP_POS_KI 0.0f
#define PITCH_UP_POS_KD 0.0f
#define PITCH_UP_POS_MAX_OUT 250.0f
#define PITCH_UP_POS_MAX_IOUT 0.0f
//原参数
//#define PITCH_UP_POS_KP -50.0f
//#define PITCH_UP_POS_KI 0.0f
//#define PITCH_UP_POS_KD 0.0f
//#define PITCH_UP_POS_MAX_OUT 180.0f
//#define PITCH_UP_POS_MAX_IOUT 0.0f

#define PITCH_UP_POS_KP_AUTO -55.0f    
#define PITCH_UP_POS_KI_AUTO 0.0f
#define PITCH_UP_POS_KD_AUTO 0.0f
#define PITCH_UP_POS_MAX_OUT_AUTO 250.0f
#define PITCH_UP_POS_MAX_IOUT_AUTO 0.0f  

#define PITCH_UP_SPEED_KP_AUTO 1.45f
#define PITCH_UP_SPEED_KI_AUTO 0.0f
#define PITCH_UP_SPEED_KD_AUTO 0.001f
#define PITCH_UP_SPEED_MAX_OUT_AUTO 10.0f
#define PITCH_UP_SPEED_MAX_IOUT_AUTO 2.0f


#define PITCH_DOWN_SPEED_KP 1.0f
#define PITCH_DOWN_SPEED_KI 0.0001f
#define PITCH_DOWN_SPEED_KD 0.0f
#define PITCH_DOWN_SPEED_MAX_OUT 9.0f
#define PITCH_DOWN_SPEED_MAX_IOUT 2.0f

#define PITCH_DOWN_POS_KP -1.25f
#define PITCH_DOWN_POS_KI 0.0f
#define PITCH_DOWN_POS_KD -0.8f
#define PITCH_DOWN_POS_MAX_OUT_UP 60.0f
#define PITCH_DOWN_POS_MAX_OUT_DOWN 7.5f
#define PITCH_DOWN_POS_MAX_IOUT 0.0f
//粗调参数
#define YAW_SPEED_KP 0.65f
#define YAW_SPEED_KI 0.005f
#define YAW_SPEED_KD 0.0f
#define YAW_SPEED_MAX_OUT 10800.0f 
#define YAW_SPEED_MAX_IOUT 300.0f

#define YAW_POS_KP 120.0f
#define YAW_POS_KI 0.0f
#define YAW_POS_KD 150.0f
#define YAW_POS_MAX_OUT 14400.0f
#define YAW_POS_MAX_IOUT 150.0f
//原参数
//#define YAW_SPEED_KP 0.55f
//#define YAW_SPEED_KI 0.005f
//#define YAW_SPEED_KD 0.0f
//#define YAW_SPEED_MAX_OUT 9600.0f 
//#define YAW_SPEED_MAX_IOUT 300.0f

//#define YAW_POS_KP 85.0f
//#define YAW_POS_KI 0.0f
//#define YAW_POS_KD 150.0f
//#define YAW_POS_MAX_OUT 10800.0f
//#define YAW_POS_MAX_IOUT 150.0f

//yaw自瞄pid参数
#define YAW_SPEED_KP_AUTO      	0.65f
#define YAW_SPEED_KI_AUTO       0.005f
#define YAW_SPEED_KD_AUTO       0.0f
#define YAW_SPEED_MAX_OUT_AUTO  10800.0f 
#define YAW_SPEED_MAX_IOUT_AUTO 300.0f

#define YAW_POS_KP_AUTO       120.0f
#define YAW_POS_KI_AUTO       0.0f
#define YAW_POS_KD_AUTO       150.0f
#define YAW_POS_MAX_OUT_AUTO  14400.0f
#define YAW_POS_MAX_IOUT_AUTO 150.0f

extern state_t auto_shoot_on,auto_shoot_off;// 自瞄状态机：开/关
extern state_t gimbal_switch,gimbal_keep;// 俯仰切换状态机：切换中/保持
extern state_t rc_ctrl_mode,pc_ctrl_mode,reset_mode; // 控制模式状态机：遥控/PC

#endif