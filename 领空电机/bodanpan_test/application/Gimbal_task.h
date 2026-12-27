#ifndef _GIMBAL_TASK
#define _GIMBAL_TASK


#define DATA_LIMIT(n,min,max)				((n)>(max) ? (max) : ((n)<(min) ? (min) : (n)))
#define RAMP_CTRL(ref,set,acc)	((ref) + DATA_LIMIT((acc),0,1) * ((set) - (ref)))
#define RAMP(ref,set,add)	((ref)<(set) ? (ref)+(add) : (ref)-(add))

#define GRAVITY_BALANCE(n)			-6.6*cosf(n+PI/9.0f)//ÄâºÏÇúÏß

#include "main.h"
#include "struct_typedef.h"
#include "pid.h"
#include "can_transmit_manage.h"



extern float out[3];

extern void CAN_Gimbal_CMD(int16_t v_0,int16_t v_1); 

void Gimbal_Task(void const * argument);

#endif


