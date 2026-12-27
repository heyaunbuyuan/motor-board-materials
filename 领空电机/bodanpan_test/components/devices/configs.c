#include "configs.h"
#include "remote_control.h"
#include <stdint.h>
#include <stdio.h>

gimbal_data_t gimbal_data;
fric_data_t fric_data;

fric_data_t fric_data_last;
chassis_data_t chassis_data;

uint8_t dm_start_flag;
float a = 10;
uint16_t ch4_cnt;
//**************PID闁跨喐鏋婚幏鐑芥晸閺傘倖瀚?******************//
	//************speed***************//


//********************************//

float i_abs(int16_t a)
{
    return (float)a*(a<0?-1.0f:1.0f);
}

float degree_to_rad(float degree)
{
	return (degree/180.0f)*PI;
}

float rad_to_degree(float rad)
{
	return (rad/PI)*180.0f;
}

float ret_angle(float midx,float midy,float dx,float dy)
{
	dx=dx-midx, dy=dy-midy;
	if(dx==0 && dy==0){
		return 90.0f;
	}
	else{
		return rad_to_degree(atan2(dy,dx));
	}
}

void dm_motor_init(DM_motor_data_t *DM_motor_data,gimbal_control_t *gimbal_control)
{
	DM_motor_data->lost_cnt=0;
	
	for(int i=0;i<2;i++){

		feedforward_init(&gimbal_control[i].angle_ff, PITCH_ANGLE_FEEDFORWARD_K1, PITCH_ANGLE_FEEDFORWARD_K2, PITCH_ANGLE_FEEDFORWARD_MAX);
		feedforward_init(&gimbal_control[i].speed_ff, PITCH_SPEED_FEEDFORWARD_K1, PITCH_SPEED_FEEDFORWARD_K2, PITCH_SPEED_FEEDFORWARD_MAX);

		DM_motor_data[i].motor_mode=MOTOR_DISABLE;

	}

		feedforward_init(&gimbal_control[2].angle_ff, YAW_ANGLE_FEEDFORWARD_K1, YAW_ANGLE_FEEDFORWARD_K2, YAW_ANGLE_FEEDFORWARD_MAX);
		feedforward_init(&gimbal_control[2].speed_ff, YAW_SPEED_FEEDFORWARD_K1, YAW_SPEED_FEEDFORWARD_K2, YAW_SPEED_FEEDFORWARD_MAX);

		DM_motor_data[0].pos_zero = 0.0;
		DM_motor_data[1].pos_zero = 0.0;

}

//斜坡（渐变）函数，作用是让一个值每次只走固定步长、平滑逼近目标值
void ramp_function(float *data_in,float data_out,float k,uint8_t control_mode)
{
	if(control_mode==0){
		if(data_out!=*data_in){
			if(fabs(data_out-*data_in)<k/10.0f){
				*data_in=data_out;
			}
			else{
				*data_in+=k*(data_out-*data_in>0?1.0f:-1.0f);
			}
		}
	}
	else{
		if(data_out!=*data_in){
			if(fabs(data_out-*data_in)<k){
				*data_in=data_out;
			}
		}
		else{
			*data_in+=k*(data_out-*data_in>0?1.0f:-1.0f);
		}
	}
}

//状态机的调度函数，用于检查并切换状态
void FSM_Run(FSM_t *fsm)
{
	if (fsm->next != NULL) {// 离开旧状态
		if (fsm->current->exit)
			fsm->current->exit();
		// 切换
			fsm->current = fsm->next;fsm->next= NULL;
		// 进入新状态
		if (fsm->current->enter)
			fsm->current->enter();
	}
	// 执行当前状态的运行逻辑if (fsm->current->run)
	fsm->current->run();
}

