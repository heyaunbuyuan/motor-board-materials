#include "Selfcheck_task.h"
#include "configs.h"
#include "dji_motor.h"
#include "dm_motor.h"
#include "keth_motor.h"
#include "cmsis_os.h"
#include "Switch_task.h"
static void check_dm_motors(void)
{

	if(gimbal_data.pitch_motor_data[0].lost_cnt >= 50 || gimbal_data.pitch_motor_data[1].lost_cnt >= 50 )
		enable_DM();
	if(fabs(gimbal_data.gimbal_control[1].given_current)>=10||fabs(gimbal_data.gimbal_control[0].given_current)>=10)
		enable_DM();
}

static void check_keth_motors(void)
{
 if(gimbal_data.yaw_motor_data.lost_cnt >= 50  ){
	 keth_motor_enable(0x141);
	gimbal_data.yaw_motor_data.lost_cnt = 0;
 }
 if(fric_data.dial_motor_data.lost_cnt >= 50  ){
	 fric_data.dial_motor_data.lost_cnt = 0;
	 keth_motor_enable(0x142);}
}
//¿ÉÒÔ¿¼ÂÇ 
void Selfcheck_task(void const * argument)
{
	vTaskDelay(8000);
    while (1) {
			check_keth_motors();
			check_dm_motors();
      vTaskDelay(SELFCHECK_TASK_PERIOD);
    }
}