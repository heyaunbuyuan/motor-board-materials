#include "Shoot_task.h"
#include "configs.h"
#include "dji_motor.h"
#include "keth_motor.h"
#include "pid.h"
#include <stdint.h>

shoot_control_t shoot_control[3];
uint16_t fric_stop_cnt = 0;
dail_control_t dail_control;//储存拨弹电机控制数据
fp32 heat_value = 0;//当前热量值
uint16_t if_shoot = 0;

#define SHOOT_HEAT_REMAIN_VALUE     40
#define HEAT_PROTECTION
#define DAIL_POS_ZERO 0//拨盘角度零位基准，机械装配有偏差时直接修改这个值就彳亍

//本地热量控制
void Heat_Control()
{	 
	uint8_t if_shoot;
	//弹丸检测
	if(shoot_control[0].shoot_if == 1&&shoot_control[1].shoot_if == 1)
	{
		if_shoot = 1;
	}
	else 
		if_shoot = 0;
	if(if_shoot)
	{
		heat_value += 10;
	}
	heat_value -= (fp32)chassis_data.chassis_receive.shooter_barrel_cooling_value/500.0f;//每周期冷却值
	if(heat_value <= 0) heat_value = 0;//冷却
	
	if(heat_value >= chassis_data.chassis_receive.shooter_barrel_heat_limit ) dail_control.target_speed = 0;//热量到上限就停止
	
}


void Shoot_Motor_Init(dji_motor_measure_t *m_3508)
{
	uint8_t i;

	PID_clear(&shoot_control[0].pid_speed);
	PID_clear(&shoot_control[1].pid_speed);
	fric_data.fric_freq =10;
	fric_data.basic_speed_rpm =5250;
	keth_motor_enable(0x142);//使能瓴控电机（CAN ID 0x142）（拨弹盘电机）
	fric_data.fric_mode = auto_shoot;//自动射击模式
	dail_control.target_angle = fric_data.dial_motor_data.angle;//目标角初始化为当前角度
	for(i=0;i<2;i++){
		fp32 motor_speed_pid[3]={shoot_kp_speed[i],shoot_ki_speed[i],0.0f};
		m_3508[i].ecd=0;
		m_3508[i].given_current=0;
  		m_3508[i].speed_rpm=0;
		m_3508[i].id=i+1;
		m_3508[i].lost_cnt=0;
		if(i==1||i==0)
			PID_init(&shoot_control[i].pid_speed,PID_POSITION,motor_speed_pid,12000,1200);
		weighted_filter_init(&shoot_control[0].fric_filter,0.4,3);
		weighted_filter_init(&shoot_control[1].fric_filter,0.4,3);
		shoot_control[i].shoot_if = 1;
	}
}

//设定发射电机速度
void Shooting_Set(dji_motor_measure_t *m_3508,shoot_control_t *shoot_control ,int speed)//电机反馈数据，控制结构数据，目标速度
{
	float input;
	int16_t current[2];
	uint8_t i;
	for(i=0;i<2;i++){
		if(m_3508[i].id==1)//两电机一个正转一个反转来发射
			shoot_control[i].rpm_set=speed;
		else 
			shoot_control[i].rpm_set=-speed;
		
		if(shoot_control[i].rpm_set>8000)
			shoot_control[i].rpm_set = 0;
	
		input = ewma_filter_update(&shoot_control[i].fric_filter,m_3508[i].speed_rpm);// 转速滤波
		SHOOT_PID_calc(&shoot_control[i].pid_speed,&shoot_control[i],m_3508->id);//速度环计算并存入控制结构里
		
		//遥控器部分，拨杆 s[0] 拨到下位时，强制电流为 0（停转）
		if(rc_ctrl.rc.s[0] != RC_SW_DOWN)
			current[i] = shoot_control[i].pid_speed.out;
		else 
			current[i] = 0 ;
		
		//目标转速极低（<20 rpm，接近停转）时清空积分项，防止积分饱和导致恢复时过冲。
		if(speed < 20)
			shoot_control[i].pid_speed.Iout = 0;
	}


	CAN_3508s_Send(current[0],current[1],0,0);
}

uint16_t dial_single_cnt = 0;//单发计数
uint16_t dial_stop_cnt = 0;//卡弹计数

float target_dail_speed = 0;//拨弹盘电机目标速度


//拨弹盘电机控制
void Dial_Motor_Control(keth_motor_data_t *dial_motor)
{
	//卡弹/堵转检测并修复
	if(abs(dial_motor->given_current) > 5500 && abs(dial_motor->speed_dps) < 16)
 	{
		dial_stop_cnt++;
		if(dial_stop_cnt > 150)
		{
				dail_control.target_speed = -dail_control.target_speed;//反转去除卡弹
				keth_speed_control(dail_control.target_speed, 1800, 0x142);

				vTaskDelay(150);
				Shoot_Motor_Init(fric_data.fric_motor_data);
				dial_stop_cnt = 0;
		}
		return ;
	}
	
//	if (fric_data.fric_gear == FRIC_START && (fric_data.allow_fire == 1|| //手动开火开关
//		(nuc_receive_data.aim_data_received.is_fire 
//	== 2 && fric_data.auto_shoot_fsm.current->mode == POWER_ON)) )//视觉（NUC）下发发火指令，且自动射击状态机处于开启态，2为跟头并开火
	 if (fric_data.fric_gear == FRIC_START && rc_ctrl.rc.s[1] == RC_SW_UP &&
      (fric_data.auto_shoot_fsm.current->mode == POWER_OFF
          ? fric_data.allow_fire == 1
          : nuc_receive_data.aim_data_received.is_fire == 2))
	{
		if (fric_data.fric_mode == auto_shoot) {//自动连射模式
			dail_control.target_speed = -fric_data.fric_freq * 450.0f;
		}
		else
			if(fric_data.fric_mode == single_shoot){//单点模式
				if (shoot_control[0].shoot_if == 1&&shoot_control[1].shoot_if == 1) 
				{
						dial_single_cnt ++;
						dial_single_cnt %= 11;
						
						shoot_control[0].shoot_if = 0;
						shoot_control[1].shoot_if = 0;
						dail_control.target_angle = DAIL_POS_ZERO + dail_pos[dial_single_cnt];//拨弹盘电机转到对应角度
				}
				dail_control.target_speed = PID_calc(&dail_control.angle_pid, dial_motor->angle, dail_control.target_angle);//速度环
			}
	}
	else 
		dail_control.target_speed =0;

//	Heat_Control();

//		if(chassis_data.chassis_receive.shooter_17mm_1_barrel_heat + SHOOT_HEAT_REMAIN_VALUE > chassis_data.chassis_receive.shooter_barrel_heat_limit)//chassis_receive.shooter_barrel_heat_limit)
//		{
//			dail_control.target_speed = 0;
//		}
			
			
	keth_speed_control(dail_control.target_speed, 1800, 0x142);
//		if (robo_state.fric_data.fric_gear == FRIC_START) {
//			if (robo_state.fric_data.auto_fire_mode == 1) {
//				dial_motor->motor_mode = MOTOR_ECD_MODE;
//				if (nuc_receive_data.aim_data_received.is_fire == 1) {
//					if(shoot_control[0].shoot_if == 1 && shoot_control[1].shoot_if == 1) {
//						dail_control.target_angle = dial_motor->angle;
//						shoot_control[0].shoot_if = 0;
//						shoot_control[1].shoot_if = 0;
//						dail_control.target_angle += 360.0f/ 11.0f;
//						dail_control .target_speed = PID_calc(&dail_control.angle_pid, dial_motor->angle, dail_control.target_angle);
//					}
//					else {
//					dail_control .target_speed = PID_calc(&dail_control.angle_pid, dial_motor->angle, dail_control.target_angle);
//					}
//				}
//			}
//			else if(robo_state.fric_data.auto_fire_mode == 0) {
//				if (robo_state.rc_data.rc_fric == FRIC_RUNNING || robo_state.pc_data.mouse_pressed[0] == 1) {

//					
//					if (robo_state.fric_data.fric_mode == auto_shoot) {
//						dail_control.target_speed = -robo_state.fric_data.fric_freq * 450.0f;
//					}
//					else if(shoot_control[0].shoot_if == 1 && shoot_control[1].shoot_if == 1) {
//						dail_control.target_angle = dial_motor->angle;
//						shoot_control[0].shoot_if = 0;
//						shoot_control[1].shoot_if = 0;
//						dail_control.target_angle += 360.0f/ 11.0f;
//						dail_control .target_speed = PID_calc(&dail_control.angle_pid, dial_motor->angle, dail_control.target_angle);
//					}
//					else {
//					dail_control .target_speed = PID_calc(&dail_control.angle_pid, dial_motor->angle, dail_control.target_angle);
//					}
//					
//				}
//				else {
//					dail_control.target_speed = 0.0f;
//					
//				}
//			}
//			
//		}
//		keth_speed_control(dail_control.target_speed, 1800, 0x142);
//	}

}

//发射电机控制
//电机反馈值，控制电机值
void Shooting_Control(dji_motor_measure_t *m_3508,shoot_control_t *shoot_control)
{
		Shooting_Set(m_3508,shoot_control,fric_data.target_speed_rpm);
	
		if (m_3508->speed_rpm - fric_data.basic_speed_rpm> 30 &&rc_ctrl.rc.s[0] != RC_SW_DOWN) //摩擦轮已就绪（达目标转速附近）且拨杆非下位
		{
				fric_data.fric_gear = FRIC_START;
		}
		else {
				fric_data.fric_gear = FRIC_STOP;
		}
		
		//卡弹判断
		//电流大但转速低
		if((abs(m_3508[0].current) > 3500 || abs(m_3508[1].current) > 3500) && (abs(m_3508[0].speed_rpm) < 200 || abs(m_3508[1].speed_rpm) < 200))
		{
				fric_stop_cnt++;
				if(fric_stop_cnt > 300)
				{
					fric_data.fric_gear = FRIC_STOP;
					while(abs(m_3508[0].speed_rpm) < 200 || abs(m_3508[1].speed_rpm) < 200)
					{
						if(shoot_control[0].pid_speed.out <0)
						{
							shoot_control[0].pid_speed.out = 1000;
							shoot_control[1].pid_speed.out = -1000;
						}
						else
						{
							shoot_control[0].pid_speed.out = -1000;
							shoot_control[1].pid_speed.out = 1000;
						}
					}
					Shoot_Motor_Init(fric_data.fric_motor_data);
					return;
				}
		}
		m_3508[0].given_current = shoot_control[0].pid_speed.out;
		m_3508[1].given_current = shoot_control[1].pid_speed.out;
		Dial_Motor_Control(&fric_data.dial_motor_data);
}


void Shoot_task(void const *argument)
{	
	osDelay(9000);
		Shoot_Motor_Init(fric_data.fric_motor_data);
	while (1)
	{
		if((gimbal_data.gimbal_mode ==GIMBAL_MODE_DISABLE ) && gimbal_data.gimbal_mode_past !=GIMBAL_MODE_DISABLE)//失能后重新初始化各参数
		{
			Shoot_Motor_Init(fric_data.fric_motor_data);
		}
		else if(gimbal_data.gimbal_mode !=GIMBAL_MODE_DISABLE )//防止在无力状态下启动摩擦轮 会出现无力下拨弹盘电机lost_cnt累计，可以不用管
			//现在没有出现过电机掉线，看门狗对应的电机重启任务sekfcheck_task没有生效
			Shooting_Control(fric_data.fric_motor_data,shoot_control);
		vTaskDelay(2);
	}
}


