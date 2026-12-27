#ifndef CHASSIS_CONTROL_TASK_
#define CHASSIS_CONTROL_TASK_

#include "bsp_can.h"
#include "filter.h"
#include "pid.h"
#include "stdio.h"
#include "FreeRTOS.h"
#include "task.h"
#include "string.h"
#include "robot_message.h"
#include <math.h>
#include <stdint.h>
#include "can_transmit_manage.h"

float shoot_kp_speed[4]={
	8.0f,
	8.0f,
//	12.0f,
//	12.0f,
//	12.0f,
//	12.0f
};
float shoot_ki_speed[4]={
	0.0500000007f,
	0.0500000007f,
};
fp32 dail_pos[11] = {0.0f,360.0f/11.0f,360.0f/11.0f*2,360.0f/11.0f*3,360.0f/11.0f*4,360.0f/11.0f*5,360.0f/11.0f*6,360.0f/11.0f*7,360.0f/11.0f*8,360.0f/11.0f*9,360.0f/11.0f*10};
typedef struct{
	float target_speed;
	float target_angle;
	float rpm_set;
	uint8_t pos_point;
	uint8_t fric_if_past;
	uint8_t fric_if;

	pid_type_def angle_pid;
}dail_control_t;

#endif
