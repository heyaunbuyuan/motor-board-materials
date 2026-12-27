#ifndef TEST_TASK_H
#define TEST_TASK_H
#include "struct_typedef.h"
#include "pid.h"

void test_task(void const *argument);

typedef struct{
	float target_speed;
	float target_angle;
	float rpm_set;
	uint8_t pos_point;
	uint8_t fric_if_past;
	uint8_t fric_if;

	pid_type_def angle_pid;
	pid_type_def speed_pid;
}dail_control_test;

#endif
