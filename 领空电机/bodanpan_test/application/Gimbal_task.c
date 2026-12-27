#include "Gimbal_task.h"
#include "Referee.h"
#include "Vofa_send.h"
#include "bsp_can.h"
#include "can.h"
#include "configs.h"
#include "dm_motor.h"
#include "vofa_send.h"
#include "robot_message.h"
#include <stdint.h>

float gravity_current[2]={-0.65f,1.2f};//pitch重力补偿
//w_ture  过滤后的底盘角速度
//v?，代码中被注释了
WeightedFilter pitch_filter,pitch_vel_filter,yaw_vel_filter;
uint8_t abc[4];


//pitch_motor_data（电机 0）、gimbal_control（控制器 0）、pitch（IMU 实测俯仰角）
void Pitch_up_ctrl(DM_motor_data_t *pitch_motor_data,gimbal_control_t *gimbal_control,float pitch)
{
    uint8_t* tx_data;
    float angle_ff_output, speed_ff_output;//前馈值，用于叠加到pid输出项上
	
    CAN_TxHeaderTypeDef  can_tx_message;
    can_tx_message.StdId =0x001;
		can_tx_message.IDE = CAN_ID_STD;
		can_tx_message.RTR = CAN_RTR_DATA;
		can_tx_message.DLC = 0x08;   
	
		gimbal_control->INS_speed_set = PID_calc(&gimbal_control->angle_pid, pitch, gimbal_control->INS_angle_set);
		//角度环
    angle_ff_output = (fric_data.auto_shoot_fsm.current->mode== 1)?nuc_receive_data.aim_data_received.top_ampl:feedforward_calc(&gimbal_control->angle_ff, gimbal_control->INS_angle_set);
		//如果自瞄模式开启则选择nuc传来的补偿值，否则使用本地计算值
    gimbal_control->INS_speed_set += angle_ff_output;
		
    gimbal_control->INS_speed_set /= (360.0f/PI);//单位换算（笔误，正常应为180.0f，pid参数已按360调好）

    gimbal_control->given_current = PID_calc(&gimbal_control->speed_pid, pitch_motor_data->vel, gimbal_control->INS_speed_set);
		//速度环
    speed_ff_output = feedforward_calc(&gimbal_control->speed_ff, gimbal_control->INS_speed_set);//前馈计算
    gimbal_control->given_current += speed_ff_output;
		
		gimbal_control->given_current +=gravity_current[0];//重力补偿
		
		if(gimbal_data.gimbal_mode == GIMBAL_MODE_DISABLE)//失能状态
			gimbal_control->given_current = 0;
		
    tx_data = ctrl_motor(0,0,0,0,gimbal_control->given_current);
    can_send_msg(&hcan1, &can_tx_message, tx_data);
}   
//优化
void Pitch_down_ctrl(DM_motor_data_t *pitch_motor_data,gimbal_control_t *gimbal_control)
{
    uint8_t* tx_data;
    CAN_TxHeaderTypeDef  can_tx_message;	
    float angle_ff_output, speed_ff_output;
    can_tx_message.StdId =0x002;
		can_tx_message.IDE = CAN_ID_STD;
		can_tx_message.RTR = CAN_RTR_DATA;
		can_tx_message.DLC = 0x08;

    gimbal_control->INS_speed_set = PID_calc(&gimbal_control->angle_pid, pitch_motor_data->angle, gimbal_control->INS_angle_set);
		//角度环
    angle_ff_output = feedforward_calc(&gimbal_control->angle_ff, gimbal_control->INS_angle_set);
		//角度前馈
    gimbal_control->INS_speed_set += angle_ff_output;
    gimbal_control->given_current = PID_calc(&gimbal_control->speed_pid, pitch_motor_data->vel, gimbal_control->INS_speed_set);
		//速度环
    speed_ff_output = feedforward_calc(&gimbal_control->speed_ff, gimbal_control->INS_speed_set);
		//速度前馈
    gimbal_control->given_current += speed_ff_output;
		if(gimbal_data.gimbal_mode == GIMBAL_MODE_DISABLE && gimbal_data.gimbal_fsm.current->mode == GIMBAL_MODE_KEEP)
			gimbal_control->given_current = 0;
		//失能状态，同时回到KEEP 稳态，这个状态表示下电机转到失能角即0°，此时才可以无力
    tx_data = ctrl_motor(0,0,0,0,gimbal_control->given_current);
    can_send_msg(&hcan1, &can_tx_message, tx_data);
}   

float INS_gimbal_yaw_error=0.0f;

/*
  - yaw_motor_data：KETH 电机的反馈数据（重点是 speed_dps 电机实际转速）
  - gimbal_control：该轴的控制结构体，存放角度环/速度环 PID、前馈、目标值等状态
  - yaw：IMU 测得的当前偏航角
*/
void Yaw_ctrl(keth_motor_data_t *yaw_motor_data,gimbal_control_t *gimbal_control,float yaw)
{
	  uint8_t* tx_data;
    CAN_TxHeaderTypeDef  can_tx_message;
    can_tx_message.StdId =0x141;
		can_tx_message.IDE = CAN_ID_STD;
		can_tx_message.RTR = CAN_RTR_DATA;
		can_tx_message.DLC = 0x08;
	
    float angle_ff_output, speed_ff_output,yaw_motor_speed;//,INS_gimbal_yaw_error
	
	
		INS_gimbal_yaw_error=yaw-gimbal_control->INS_angle_set;
	
		if(INS_gimbal_yaw_error>180.0f)
			INS_gimbal_yaw_error-=360.0f;
		else if(INS_gimbal_yaw_error<-180.0f)
			INS_gimbal_yaw_error+=360.0f; 
		
    gimbal_control->INS_speed_set = PID_calc(&gimbal_control->angle_pid, INS_gimbal_yaw_error, 0);
		//角度环
    angle_ff_output = (fric_data.auto_shoot_fsm.current->mode == 1)?nuc_receive_data.aim_data_received.top_ampl:feedforward_calc(&gimbal_control->angle_ff, gimbal_control->INS_angle_set);
		//如果自瞄模式开启则选择nuc传来的补偿值，否则使用本地计算值

		//gimbal_control->INS_speed_set -= (chassis_data.chassis_receive.w_true) * 10.0f;//？ 考虑会出现0的错误数据，将w_true拉高1000，去除错误数据
		//gimbal_control->INS_speed_set += angle_ff_output;//？ 加前馈补偿
	
		yaw_motor_speed = ewma_filter_update(&yaw_vel_filter,yaw_motor_data->speed_dps);//yaw电机速度滤波
	
    gimbal_control->given_current = PID_calc(&gimbal_control->speed_pid, yaw_motor_speed, gimbal_control->INS_speed_set);
		//速度环
    //speed_ff_output = feedforward_calc(&gimbal_control->speed_ff, gimbal_control->INS_speed_set);
//    gimbal_control->given_current += speed_ff_output;
		if(gimbal_data.gimbal_mode == GIMBAL_MODE_DISABLE)
			gimbal_control->given_current = 0;
		
		tx_data = keth_current_control((int16_t)gimbal_control->given_current);
		can_send_msg(&hcan2, &can_tx_message, tx_data);
		
		
    //Vofa_Send_Data4(chassis_data.chassis_receive.w, INS_gimbal_yaw_error, gimbal_data.gimbal_control[2].INS_speed_set, yaw_motor_data->speed_dps);
//		 Vofa_Send_Data4(gimbal_control->INS_angle_set,  // ch1 位置设定
//                  INS_gimbal_yaw_error,             // ch2 位置误差
//                  gimbal_data.imu_datas.yaw,    // ch3 c板当前角度
//                  yaw_motor_speed);                 // ch4 速度反馈(滤波后更平滑)
		
//		 Vofa_Send_Data4(gimbal_control->INS_angle_set,  // ch1 位置设定
//							INS_gimbal_yaw_error,             // ch2 位置误差
//							gimbal_data.imu_datas.pitch,    // ch3 c板当前角度
//							gimbal_data.gimbal_control[0].INS_angle_set);// 
		
}   

void Gimbal_task(void const * argument)
{
		
    // Wait for IMU data with timeout (max 5 seconds)
    while (gimbal_data.imu_datas.pitch == 0) { // 100 * 50ms = 5 seconds，一直阻塞至IMU 解算出的云台俯仰角为可靠值
        vTaskDelay(100);
    }
		weighted_filter_init(&yaw_vel_filter,0.85,4);		//初始化 yaw 电机速度的 EWMA 加权滤波
		
    dm_motor_init(gimbal_data.pitch_motor_data,gimbal_data.gimbal_control);
    keth_motor_enable(0x141);//yaw电机使能
    // If motor timeout, continue anyway (might be a CAN communication issue)
    vTaskDelay(10);

		while((gimbal_data.pitch_motor_data[0].err == 0 || gimbal_data.pitch_motor_data[1].err == 0)) { // 100 * 100ms = 10 seconds
        enable_DM();//两个pitch电机使能
        vTaskDelay(100);
    }
	
//				yaw_motor_init();

    while(1)
    {
	// 		 if(gimbal_data.power_data.GB_power == 1&&gimbal_data.power_data.GB_power_past == 0)
	//  {
	// 					vTaskDelay(100);
	// 		__set_FAULTMASK(1); 
	// 		NVIC_SystemReset();
		 
	//  }
			if(gimbal_data.gimbal_mode == GIMBAL_MODE_DISABLE)
				gimbal_data.gimbal_control[2].INS_angle_set = gimbal_data.imu_datas.yaw;//把 yaw 目标角同步为当前实测 yaw 角，防止切换模式时电机猛转
			
			
			Pitch_up_ctrl(&gimbal_data.pitch_motor_data[0],&gimbal_data.gimbal_control[0],gimbal_data.imu_datas.pitch);
			Pitch_down_ctrl(&gimbal_data.pitch_motor_data[1],&gimbal_data.gimbal_control[1]);
			Yaw_ctrl(&gimbal_data.yaw_motor_data,&gimbal_data.gimbal_control[2],gimbal_data.imu_datas.yaw);
			vTaskDelay(1);
    }
}
