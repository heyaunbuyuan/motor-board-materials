#ifndef CONFIGS_H
#define CONFIGS_H

#include "Filter.h"
#include "remote_control.h"
#include "struct_typedef.h"
#include <math.h>
#define ROBT_ID 0x03
#define OMNI_ID 0x04

#include "main.h"
#include "arm_math.h"
#include "dji_motor.h"
#include "dm_motor.h"
#include "keth_motor.h"
#include "feedforward.h"
#include <stdint.h>

#define PITCH_UP 0
#define PITCH_DOWN 1

#define True 	0x01
#define False 	0x00

#define YAW_ANGLE_FEEDFORWARD_K1 80
#define YAW_ANGLE_FEEDFORWARD_K2 100
#define YAW_ANGLE_FEEDFORWARD_MAX 1000
#define YAW_SPEED_FEEDFORWARD_K1 20
#define YAW_SPEED_FEEDFORWARD_K2 40
#define YAW_SPEED_FEEDFORWARD_MAX 200

#define PITCH_ANGLE_FEEDFORWARD_K1 12
#define PITCH_ANGLE_FEEDFORWARD_K2 8
#define PITCH_ANGLE_FEEDFORWARD_MAX 5
#define PITCH_SPEED_FEEDFORWARD_K1 8
#define PITCH_SPEED_FEEDFORWARD_K2 4
#define PITCH_SPEED_FEEDFORWARD_MAX 2

#define KEYS_W gimbal_data.pc_data.pc_pressed[0]
#define KEYS_S gimbal_data.pc_data.pc_pressed[1]
#define KEYS_A gimbal_data.pc_data.pc_pressed[2]
#define KEYS_D gimbal_data.pc_data.pc_pressed[3]
#define KEYS_SHIFT gimbal_data.pc_data.pc_pressed[4]
#define KEYS_CTRL gimbal_data.pc_data.pc_pressed[5]
#define KEYS_Q gimbal_data.pc_data.pc_pressed[6]
#define KEYS_E gimbal_data.pc_data.pc_pressed[7]
#define KEYS_R gimbal_data.pc_data.pc_pressed[8]
#define KEYS_F gimbal_data.pc_data.pc_pressed[9]
#define KEYS_G gimbal_data.pc_data.pc_pressed[10]
#define KEYS_Z gimbal_data.pc_data.pc_pressed[11]
#define KEYS_X gimbal_data.pc_data.pc_pressed[12]
#define KEYS_C gimbal_data.pc_data.pc_pressed[13]
#define KEYS_V gimbal_data.pc_data.pc_pressed[14]
#define KEYS_B gimbal_data.pc_data.pc_pressed[15]

#define KEYS_W_PAST gimbal_data.pc_data.pc_pressed_past[0]
#define KEYS_S_PAST gimbal_data.pc_data.pc_pressed_past[1]
#define KEYS_A_PAST gimbal_data.pc_data.pc_pressed_past[2]
#define KEYS_D_PAST gimbal_data.pc_data.pc_pressed_past[3]
#define KEYS_SHIFT_PAST gimbal_data.pc_data.pc_pressed_past[4]
#define KEYS_CTRL_PAST gimbal_data.pc_data.pc_pressed_past[5]
#define KEYS_Q_PAST gimbal_data.pc_data.pc_pressed_past[6]
#define KEYS_E_PAST gimbal_data.pc_data.pc_pressed_past[7]
#define KEYS_R_PAST gimbal_data.pc_data.pc_pressed_past[8]
#define KEYS_F_PAST gimbal_data.pc_data.pc_pressed_past[9]
#define KEYS_G_PAST gimbal_data.pc_data.pc_pressed_past[10]
#define KEYS_Z_PAST gimbal_data.pc_data.pc_pressed_past[11]
#define KEYS_X_PAST gimbal_data.pc_data.pc_pressed_past[12]
#define KEYS_C_PAST gimbal_data.pc_data.pc_pressed_past[13]
#define KEYS_V_PAST gimbal_data.pc_data.pc_pressed_past[14]
#define KEYS_B_PAST gimbal_data.pc_data.pc_pressed_past[15]

#define MOUSE_LEFT_PRESSED gimbal_data.pc_data.mouse_pressed[0]
#define MOUSE_RIGHT_PRESSED gimbal_data.pc_data.mouse_pressed[1]
#define MOUSE_LEFT_PRESSED_PAST gimbal_data.pc_data.mouse_pressed_past[0]

#define MOUSE_MOVE_X rc_ctrl.mouse.x
#define MOUSE_MOVE_MID rc_ctrl.mouse.z
#define MOUSE_MOVE_Y rc_ctrl.mouse.y

#define X_MOVE_GATE 	5
#define X_SENS_ANGLE 	0.0015f
#define X_SENS_ECD		0.015f
#define Y_MOVE_GATE 	5
#define Y_SENS_ANGLE 	0.001f
#define Y_SENS_ECD		0.05f

#define PITCH_POS_ZERO -0.58f

#define X_MOVE_MAX_TAR 0.50f
#define Y_MOVE_MAX_TAR 0.35f

typedef enum{
  GIMBAL_MODE_DISABLE,
  GIMBAL_MODE_NORMAL,
	GIMBAL_MODE_UP,
	GIMBAL_MODE_DOWN
}Gimbal_mode;

typedef enum{
  GIMBAL_SWITCH,//切换状态
  GIMBAL_MODE_KEEP,//保持状态
}Gimbal_run_mode;

typedef enum{
	ROBOT_REMOTE_MODE,//遥控
	ROBOT_PC_MODE,//客户端
	ROBOT_RESET
}Control_mode;

typedef enum{
	single_shoot,//单点
	auto_shoot//自瞄
}Fric_mode;

typedef enum{
	LIFT_DOWN,
	LIFT_UP,
	LIFT_HALF_UP
}Lift_mode;

typedef enum{
	ROTATE_NORMAL,
	ROTATE_SINE
}Rotate_mode;

typedef enum{
	CHASSIS_MODE_DISABLE,
	CHASSIS_MODE_FREE,
	CHASSIS_MODE_FOLLOW,
	CHASSIS_MODE_ROTATE,//小陀螺
}Chassis_mode;

typedef enum{
	POWER_OFF,
	POWER_ON,
}Power_state_t;

typedef enum{
	WALK_MODE,
	RUN_MODE,
}Chassis_SP_mode;

typedef enum{
	FRIC_STOP,// 摩擦轮停止（未起转 / 停机）  
	FRIC_START,// 摩擦轮已起转（转速达到设定值，可射击）   
	FRIC_RUNNING,// 摩擦轮运行中（旧版本用，表示拨杆触发射击）
}Fric_gear;

typedef struct{
	Power_state_t GB_power;//底盘功率是否开启
	Power_state_t GB_power_past;//上一状态
	Power_state_t AB_power;//超电功率是否开启
	Power_state_t AB_power_past;//上一状态
}power_data_t;

typedef struct{
	power_data_t power_data;
	uint16_t shooter_barrel_cooling_value;//枪管冷却值
	uint16_t shooter_barrel_heat_limit;//枪管热量上限
	uint16_t shooter_17mm_1_barrel_heat;// 17mm 枪管 1 的当前热量
	uint8_t robot_id;//机器人的编号
	float w;//底盘旋转角速度
	float w_last;//上一次的角速度
	uint8_t receive_lost_cnt;   // 新增：底盘失联计数
	float w_true;               // 新增：底盘角速度实际值
}chassis_receive_t;

typedef struct{
	float pitch;
	float yaw;
	float roll;
	float pitch_last;
	float yaw_last;
	float roll_last;
	
	uint8_t imu_reset;
}imu_datas_t;

typedef struct
{
	fp32 INS_speed_set;
  	fp32 INS_angle_set;
	fp32 given_current;

	fp32 angle_set_buff;
	pid_type_def speed_pid;
	pid_type_def angle_pid;
	
	ff_type_def angle_ff;  
	ff_type_def speed_ff; 

	KF_t kf;
} gimbal_control_t;

typedef struct{
	uint8_t mode;
	void (*run)(void);
	void (*exit)(void);
	void (*enter)(void);
}state_t;

typedef struct{
	uint8_t pc_fric_rpm_change_flag;
	uint8_t rc_left_pc_change_flag;
	uint8_t pc_pressed[16];
	uint8_t pc_pressed_past[16];
	uint8_t mouse_pressed[2];
	uint8_t mouse_pressed_past[2];
	int16_t mouse_move[3];
	Chassis_mode chassis_mode_pc;
	float pc_vx_set;
	float pc_vy_set;
	float pc_vw_set;
	uint8_t ctrl_set;
} pc_data_t;

typedef struct{
	state_t *current;//当前状态
	state_t *next;//下一个状态
}FSM_t;

typedef struct{
	Gimbal_mode gimbal_mode;
	Gimbal_mode gimbal_mode_past;
	FSM_t ctrl_mode_fsm;
	FSM_t gimbal_fsm;
	DM_motor_data_t pitch_motor_data[2];
	keth_motor_data_t yaw_motor_data;
	gimbal_control_t gimbal_control[3];
	imu_datas_t imu_datas;
	pc_data_t pc_data;
}gimbal_data_t;

typedef struct{
	Chassis_mode chassis_mode;
	int8_t chassis_v_x;
	int8_t chassis_v_y;
	int8_t chassis_v_w;
	Chassis_SP_mode chassis_sp_mode;
	chassis_receive_t chassis_receive;
	uint8_t chassis_reset;
	Lift_mode lift_mode;
	Rotate_mode rotate_mode;
}chassis_data_t;

typedef struct{
	Fric_gear fric_gear;
	uint16_t target_speed_rpm;
	uint16_t basic_speed_rpm;
	uint8_t fric_freq;
	uint8_t allow_fire;
	Fric_mode fric_mode;
	FSM_t auto_shoot_fsm;
	dji_motor_measure_t fric_motor_data[2];
	keth_motor_data_t dial_motor_data;
} fric_data_t;

extern fric_data_t fric_data;
extern gimbal_data_t gimbal_data;
extern fric_data_t fric_data_last;
extern uint8_t dm_start_flag;
extern chassis_data_t chassis_data;
void FSM_Run(FSM_t *fsm);
void dm_motor_init(DM_motor_data_t *DM_motor_data,gimbal_control_t *gimbal_control);
void ramp_function(float *data_in,float data_out,float k,uint8_t control_mode);
void configs_update(void);
float ret_angle(float midx,float midy,float dx,float dy);
float rad_to_degree(float rad);
float degree_to_rad(float degree);
float i_abs(int16_t a);

#endif
