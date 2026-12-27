/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       test_task.c/h
  * @brief      buzzer warning task.蜂鸣器报警任务
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Nov-11-2019     RM              1. done
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#include "test_task.h"
#include "main.h"
#include "cmsis_os.h"
#include "keth_motor.h"
#include "configs.h"
#include "pid.h"
#include "bsp_can.h"
#include <math.h>

/**
  * @brief          test task
  * @param[in]      pvParameters: NULL
  * @retval         none
  */
/**
  * @brief          test任务
  * @param[in]      pvParameters: NULL
  * @retval         none
  */
	
#define DIAL_MOTOR_ID   0x142   // 拨弹盘电机 CAN ID
#define DIAL_IQ_LIMIT   1800    // 0xA2 速度环电流限幅

dail_control_test dail_c;//电机参数

uint8_t mode         = 0;     // 0=速度模式 1=角度模式 2=双环控制模式
float   angle_kp     = 30.0f; // 位置环 Kp
float   angle_ki     = 0.0f;  // 位置环 Ki
float   angle_kd     = 0.0f;  // 位置环 Kd
float   max_out=3000.0f;
float   max_iout=800.0f;
float speed_kp     = 0.2f;    // 速度环 Kp
float speed_ki     = 0.0f;    // 速度环 Ki
float speed_kd     = 0.0f;    // 速度环 Kd
float speed_max_out  = 1800.0f; // 电流限幅
float speed_max_iout = 500.0f;

static uint8_t last_mode = 0;

extern fric_data_t fric_data;//电机can回调数据在该结构体的dial_motor_data里

static float angle_wrap(float target, float current)
{
		float e = target - current;
		while (e > 180.0f) e -= 360.0f;
		while (e < -180.0f) e += 360.0f;
		return e;
}	

 void keth_current_send(int16_t iqControl, uint32_t motor_id)
  {
      static CAN_TxHeaderTypeDef tx_header;
      static uint8_t data[8] = {0};

      data[0] = 0xA1;
      data[4] = (uint8_t)(iqControl & 0xFF);
      data[5] = (uint8_t)((iqControl >> 8) & 0xFF);

      tx_header.StdId = motor_id;
      tx_header.ExtId = 0;
      tx_header.IDE = CAN_ID_STD;
      tx_header.RTR = CAN_RTR_DATA;
      tx_header.DLC = 0x08;

      can_send_msg(&hcan1, &tx_header, data);
  }

void test_task(void const * argument)
{
			keth_motor_enable(DIAL_MOTOR_ID);
      vTaskDelay(10);   // 等电机开始回传反馈

      float p[3] = {angle_kp, angle_ki, angle_kd};
			float p_spd[3] = {speed_kp, speed_ki, speed_kd};
      PID_init(&dail_c.angle_pid, PID_POSITION, p, max_out, max_iout);
			PID_init(&dail_c.speed_pid, PID_POSITION, p_spd, speed_max_out, speed_max_iout);

      while (1)
      {
					keth_motor_data_t *m = &fric_data.dial_motor_data;   //回调数据
					
          // 切进角度/双环模式的瞬间，锁当前角（避免突跳）
					if ((mode == 1 || mode == 2) && (last_mode != 1 && last_mode != 2))
							dail_c.target_angle = m->angle;
					
          last_mode = mode;

          float speed_cmd=0.0f;
					
          if (mode==1)//角度模式
					{
              speed_cmd = PID_calc(&dail_c.angle_pid, 0.0f, angle_wrap(dail_c.target_angle, m->angle));
							keth_speed_control(speed_cmd, DIAL_IQ_LIMIT, DIAL_MOTOR_ID);
							PID_clear(&dail_c.speed_pid);
					}
          else if(mode==0)//速度模式
          {
							keth_speed_control(dail_c.target_speed, DIAL_IQ_LIMIT, DIAL_MOTOR_ID);
							PID_clear(&dail_c.angle_pid);
							PID_clear(&dail_c.speed_pid);
          }
					else if (mode==2)//双环
					{
							float ts = PID_calc(&dail_c.angle_pid, 0.0f, angle_wrap(dail_c.target_angle, m->angle));
							float iq = PID_calc(&dail_c.speed_pid, (float)m->speed_dps, ts);
							keth_current_send((int16_t)iq, DIAL_MOTOR_ID);
					}

          vTaskDelay(2);
      }		
}



