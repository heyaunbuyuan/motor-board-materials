#include "Switch_task.h"
#include "AHRS_middleware.h"
#include "main.h"
#include "remote_control.h"
#include "robot_message.h"

state_t auto_shoot_on,auto_shoot_off;// 自瞄状态机：开/关
state_t gimbal_switch,gimbal_keep;// 俯仰切换状态机：切换中/保持
state_t rc_ctrl_mode,pc_ctrl_mode,reset_mode; // 控制模式状态机：遥控/PC

fp32 pitch_down_set[4]={0.0f,65.0f,85.0f,0.0f};//下电机在不同 gimbal_mode 下的目标角度
/*
	- 失能（DISABLE）→ 0°
  - 正常（NORMAL）→ 65°
  - 上（UP）→ 85°
  - 下（DOWN）→ 0°
*/

fp32 pitch_up_pos_pid[3]={PITCH_UP_POS_KP,PITCH_UP_POS_KI,PITCH_UP_POS_KD};//角度环，手动
fp32 pitch_up_speed_pid[3]={PITCH_UP_SPEED_KP,PITCH_UP_SPEED_KI,PITCH_UP_SPEED_KD};//速度环，手动
fp32 pitch_up_speed_pid_auto[3]={PITCH_UP_SPEED_KP_AUTO,PITCH_UP_SPEED_KI_AUTO,PITCH_UP_SPEED_KD_AUTO};//速度环，自瞄
fp32 pitch_up_pos_pid_auto[3]={PITCH_UP_POS_KP_AUTO,PITCH_UP_POS_KI_AUTO,PITCH_UP_POS_KD_AUTO};//角度环，自瞄 

fp32 pitch_down_pos_pid[3]={PITCH_DOWN_POS_KP,PITCH_DOWN_POS_KI,PITCH_DOWN_POS_KD};//角度环，手动
fp32 pitch_down_speed_pid[3]={PITCH_DOWN_SPEED_KP,PITCH_DOWN_SPEED_KI,PITCH_DOWN_SPEED_KD};//速度环，自动

fp32 yaw_speed_pid[3]={YAW_SPEED_KP,YAW_SPEED_KI,YAW_SPEED_KD};//速度环，手动
fp32 yaw_pos_pid[3]={YAW_POS_KP,YAW_POS_KI,YAW_POS_KD};//角度环，手动

fp32 yaw_speed_pid_auto[3]={YAW_SPEED_KP_AUTO, YAW_SPEED_KI_AUTO, YAW_SPEED_KD_AUTO};//速度环，自瞄
fp32 yaw_pos_pid_auto[3]={YAW_POS_KP_AUTO,  YAW_POS_KI_AUTO,  YAW_POS_KD_AUTO};//角度环，自瞄


//自瞄模式角度设定
static void auto_shoot_on_run(){
//    gimbal_data.gimbal_control[0].INS_angle_set = nuc_transmit_data.robot_gimbal_data_send.pitch;//原代码
//    gimbal_data.gimbal_control[2].INS_angle_set = nuc_transmit_data.robot_gimbal_data_send.yaw;
	 if(nuc_receive_data.aim_data_received.success){          //有目标才跟随
				gimbal_data.gimbal_control[0].INS_angle_set = nuc_receive_data.aim_data_received.pitch;
				gimbal_data.gimbal_control[2].INS_angle_set = nuc_receive_data.aim_data_received.yaw;
		}
}


//进入自瞄模式准备
static void auto_shoot_enter(){
		//锁到当前 IMU 实测角
    gimbal_data.gimbal_control[2].INS_angle_set = gimbal_data.imu_datas.yaw;
    gimbal_data.gimbal_control[0].INS_angle_set = gimbal_data.imu_datas.pitch;
	
    //fric_data.fric_mode = single_shoot;//摩擦轮切到单发模式
		//进入自瞄模式不需要切换成单发，当右上拨杆调到中间且开启自瞄模式，由上位机控制是否发射
		//原来无法发射bug（未修复）：未初始化 dail_control.angle_pid等，导致输出为0
	
		//把积分/微分历史清零
    PID_clear(&gimbal_data.gimbal_control[0].speed_pid);
    PID_clear(&gimbal_data.gimbal_control[0].angle_pid);
    PID_clear(&gimbal_data.gimbal_control[2].speed_pid);
    PID_clear(&gimbal_data.gimbal_control[2].angle_pid);

		//pid切换为auto 参数
    PID_init(&gimbal_data.gimbal_control[0].speed_pid,PID_POSITION,pitch_up_speed_pid_auto,PITCH_UP_SPEED_MAX_OUT_AUTO,PITCH_UP_SPEED_MAX_IOUT_AUTO);
    PID_init(&gimbal_data.gimbal_control[0].angle_pid,PID_POSITION,pitch_up_pos_pid_auto,PITCH_UP_POS_MAX_OUT_AUTO,PITCH_UP_POS_MAX_IOUT_AUTO);
	
    PID_init(&gimbal_data.gimbal_control[2].speed_pid,PID_POSITION,yaw_speed_pid_auto,YAW_SPEED_MAX_OUT_AUTO,YAW_SPEED_MAX_IOUT_AUTO);//换成自瞄参数，换成新数组(已更换)
    PID_init(&gimbal_data.gimbal_control[2].angle_pid,PID_POSITION,yaw_pos_pid_auto,YAW_POS_MAX_OUT_AUTO,YAW_POS_MAX_IOUT_AUTO);//
}

//自瞄关闭时的周期执行：把设定值改回 angle_set_buff（遥控器累积的手动目标角）
static void auto_shoot_off_run(){
    gimbal_data.gimbal_control[0].INS_angle_set = gimbal_data.gimbal_control[0].angle_set_buff;
    gimbal_data.gimbal_control[2].INS_angle_set = gimbal_data.gimbal_control[2].angle_set_buff;
		
}

// 空函数，用作 gimbal_keep 状态的 run（保持状态不需要做事）
static void null_func (){

}


//退出自瞄模式
static void auto_shoot_exit(){
		//清 PID
    PID_clear(&gimbal_data.gimbal_control[0].speed_pid);
    PID_clear(&gimbal_data.gimbal_control[0].angle_pid);
    PID_clear(&gimbal_data.gimbal_control[2].speed_pid);
    PID_clear(&gimbal_data.gimbal_control[2].angle_pid);
		//切换成连续射击模式
    fric_data.fric_mode = auto_shoot;
		//用手动 PID参数
    PID_init(&gimbal_data.gimbal_control[0].speed_pid,PID_POSITION,pitch_up_speed_pid,PITCH_UP_SPEED_MAX_OUT,PITCH_UP_SPEED_MAX_IOUT);
    PID_init(&gimbal_data.gimbal_control[0].angle_pid,PID_POSITION,pitch_up_pos_pid,PITCH_UP_POS_MAX_OUT,PITCH_UP_POS_MAX_IOUT);
    PID_init(&gimbal_data.gimbal_control[2].speed_pid,PID_POSITION,yaw_speed_pid,YAW_SPEED_MAX_OUT,YAW_SPEED_MAX_IOUT);
    PID_init(&gimbal_data.gimbal_control[2].angle_pid,PID_POSITION,yaw_pos_pid,YAW_POS_MAX_OUT,YAW_POS_MAX_IOUT);
		//设定值锁到当前 IMU 角
    gimbal_data.gimbal_control[2].INS_angle_set = gimbal_data.imu_datas.yaw;
    gimbal_data.gimbal_control[0].INS_angle_set = gimbal_data.imu_datas.pitch;
}

//遥控模式
static void ctrl_rc_mode()
{
		//右上摇杆切换云台和底盘模式
    if(rc_ctrl.rc.s[0]==RC_SW_DOWN)
		{
        gimbal_data.gimbal_mode_past=gimbal_data.gimbal_mode;
        gimbal_data.gimbal_mode=GIMBAL_MODE_DISABLE;
        chassis_data.chassis_mode=CHASSIS_MODE_DISABLE;
    }
		else if(rc_ctrl.rc.s[0]==RC_SW_MID)
		{
      gimbal_data.gimbal_mode_past=gimbal_data.gimbal_mode;
      chassis_data.chassis_mode=CHASSIS_MODE_FREE;
      gimbal_data.gimbal_mode=GIMBAL_MODE_NORMAL;
    }
		else if(rc_ctrl.rc.s[0]==RC_SW_UP)
		{      
      gimbal_data.gimbal_mode_past=gimbal_data.gimbal_mode;
      chassis_data.chassis_mode=CHASSIS_MODE_FOLLOW;
      gimbal_data.gimbal_mode=GIMBAL_MODE_NORMAL;
    }

		//云台模式发生变化，就触发俯仰切换状态机
		if(gimbal_data.gimbal_mode != gimbal_data.gimbal_mode_past)
			gimbal_data.gimbal_fsm.next = &gimbal_switch;//请求切到 gimbal_switch，让下俯仰电机开始斜坡运动到新目标角。
		
    chassis_data.chassis_v_x = rc_ctrl.rc.ch[3]/10.0f;//前进
    chassis_data.chassis_v_y = rc_ctrl.rc.ch[2]/10.0f;//横移

    if (rc_ctrl.rc.ch[4] >0&&pitch_down_set[gimbal_data.gimbal_mode] != 0) {//小陀螺
        chassis_data.chassis_v_w = rc_ctrl.rc.ch[4]/10.0f;
		      chassis_data.chassis_mode=CHASSIS_MODE_ROTATE;
	}else		chassis_data.chassis_v_w =	0;
    if(rc_ctrl.rc.ch[4] < -30 && fric_data.auto_shoot_fsm.current->mode == POWER_OFF)// 负半程到底
        fric_data.auto_shoot_fsm.next = &auto_shoot_on;//请求开启自瞄
    else if(rc_ctrl.rc.ch[4] > -30 &&fric_data.auto_shoot_fsm.current->mode == POWER_ON)//负半程回中
        fric_data.auto_shoot_fsm.next = &auto_shoot_off;//请求关闭自瞄

    gimbal_data.gimbal_control[0].angle_set_buff-=rc_ctrl.rc.ch[1]/10000.0f;//摇杆积分
		//限幅
    if(gimbal_data.gimbal_control[0].angle_set_buff>44.0f){
        gimbal_data.gimbal_control[0].angle_set_buff=44.0f;
    }
    else if(gimbal_data.gimbal_control[0].angle_set_buff<-34.0f){
        gimbal_data.gimbal_control[0].angle_set_buff=-34.0f;
    }

    if(abs(rc_ctrl.rc.ch[0]) >= 30.0f) 		//摇杆积分
    {
        gimbal_data.gimbal_control[2].angle_set_buff-=rc_ctrl.rc.ch[0]/5000.0f;//10.0f
    }
    
    if(gimbal_data.gimbal_control[2].angle_set_buff>180.0f){
        gimbal_data.gimbal_control[2].angle_set_buff-=360.0f;
    }
    else if(gimbal_data.gimbal_control[2].angle_set_buff<-180.0f){
        gimbal_data.gimbal_control[2].angle_set_buff+=360.0f;
    }

    if(rc_ctrl.rc.s[1] >1 && pitch_down_set[gimbal_data.gimbal_mode] != 0){
        fric_data.target_speed_rpm = fric_data.basic_speed_rpm;// 基础转速
    }
    else{
        fric_data.target_speed_rpm=0;
    }
		
		if(gimbal_data.gimbal_mode == GIMBAL_MODE_DISABLE && rc_ctrl.rc.s[1] >= 2){
			chassis_data.lift_mode = LIFT_UP;
			if(rc_ctrl.rc.s[1] == 2)
				chassis_data.rotate_mode = ROTATE_SINE;
		}
				
    if(rc_ctrl.rc.s[1]==RC_SW_UP &&pitch_down_set[gimbal_data.gimbal_mode] != 0)
		{
        fric_data.allow_fire=True;//允许射击
    }
    else{
        fric_data.allow_fire=False;
    }
	    if(rc_ctrl.key.v!=0 || rc_ctrl.mouse.press_l!=0 || rc_ctrl.mouse.press_r!=0 || rc_ctrl.mouse.x!=0 || rc_ctrl.mouse.y!=0 || rc_ctrl.mouse.z!=0){
      gimbal_data.ctrl_mode_fsm.next = &pc_ctrl_mode;
    }

}

static void ctrl_pc_mode()
{    
		for(int i=0;i<16;i++){
      gimbal_data.pc_data.pc_pressed_past[i]=gimbal_data.pc_data.pc_pressed[i];
      gimbal_data.pc_data.pc_pressed[i]=(rc_ctrl.key.v>>i)&0x01;
    }
	   for(int i=0;i<2;i++){
      gimbal_data.pc_data.mouse_pressed_past[i]=gimbal_data.pc_data.mouse_pressed[i];
      gimbal_data.pc_data.mouse_pressed[i]=(i==0?rc_ctrl.mouse.press_l:rc_ctrl.mouse.press_r);
    }
		if(rc_ctrl.rc.s[1]==RC_SW_UP)
		{
        fric_data.allow_fire=True;//允许射击
    }
    else{
        fric_data.allow_fire=False;
    }
		if(gimbal_data.gimbal_mode != GIMBAL_MODE_DOWN){
			if(rc_ctrl.rc.s[0]==RC_SW_DOWN)
			{
					gimbal_data.gimbal_mode_past=gimbal_data.gimbal_mode;
					gimbal_data.gimbal_mode=GIMBAL_MODE_DISABLE;
					chassis_data.chassis_mode=CHASSIS_MODE_DISABLE;
			}
			else if(rc_ctrl.rc.s[0]==RC_SW_MID)
			{
				gimbal_data.gimbal_mode_past=gimbal_data.gimbal_mode;
				chassis_data.chassis_mode=CHASSIS_MODE_FREE;
				gimbal_data.gimbal_mode=GIMBAL_MODE_NORMAL;
			}
			else if(rc_ctrl.rc.s[0]==RC_SW_UP)
			{      
				gimbal_data.gimbal_mode_past=gimbal_data.gimbal_mode;
				chassis_data.chassis_mode=CHASSIS_MODE_FOLLOW;
				gimbal_data.gimbal_mode=GIMBAL_MODE_NORMAL;
			}
			if( KEYS_X && KEYS_C)
			{
					gimbal_data.gimbal_mode_past=gimbal_data.gimbal_mode;
					gimbal_data.gimbal_mode=GIMBAL_MODE_DOWN;
					chassis_data.chassis_mode=CHASSIS_MODE_FOLLOW;
			}
		}
		else {
				if( KEYS_X && KEYS_C)
			{
					gimbal_data.gimbal_mode=gimbal_data.gimbal_mode_past;
					chassis_data.chassis_mode=CHASSIS_MODE_FOLLOW;
				gimbal_data.gimbal_fsm.next = &gimbal_switch;
			}
		}
		
		//云台模式发生变化，就触发俯仰切换状态机
		if(gimbal_data.gimbal_mode != gimbal_data.gimbal_mode_past)
			gimbal_data.gimbal_fsm.next = &gimbal_switch;//请求切到 gimbal_switch，让下俯仰电机开始斜坡运动到新目标角。
		
	if(KEYS_W){
			gimbal_data.pc_data.pc_vx_set=1.0f;
		}else if(KEYS_S){
			gimbal_data.pc_data.pc_vx_set=-1.0f;
		}else{
			gimbal_data.pc_data.pc_vx_set=0.0f;
		}
		
		if(KEYS_D){
			gimbal_data.pc_data.pc_vy_set=1.0f;
		}else if(KEYS_A){
			gimbal_data.pc_data.pc_vy_set=-1.0f;
		}else{
			gimbal_data.pc_data.pc_vy_set=0.0f;
		}
		
		if(pitch_down_set[gimbal_data.gimbal_mode] != 0){
			if(KEYS_SHIFT){
			gimbal_data.pc_data.pc_vw_set=1.0f;
				chassis_data.chassis_mode=CHASSIS_MODE_ROTATE;
			}
			else{
				gimbal_data.pc_data.pc_vw_set=0.0f;
			}
		}
		else{
							gimbal_data.pc_data.pc_vw_set=0.0f;		}		
		
		if(KEYS_CTRL){
			gimbal_data.pc_data.ctrl_set=1.0f;
		}else{
			gimbal_data.pc_data.ctrl_set=0.0f;
		}
		
		chassis_data.chassis_v_x = gimbal_data.pc_data.pc_vx_set * (1.0f+(float)gimbal_data.pc_data.ctrl_set * 0.3f) * 50.0f;
		chassis_data.chassis_v_y = gimbal_data.pc_data.pc_vy_set * (1.0f+(float)gimbal_data.pc_data.ctrl_set * 0.3f) * 50.0f;
		chassis_data.chassis_v_w = gimbal_data.pc_data.pc_vw_set * 40.0f;	
				
		if(MOUSE_RIGHT_PRESSED==0){
			if(fric_data.auto_shoot_fsm.current == &auto_shoot_on)
				fric_data.auto_shoot_fsm.next = &auto_shoot_off;
			if(fric_data.fric_gear!=FRIC_STOP && gimbal_data.gimbal_mode!=GIMBAL_MODE_DISABLE)
			{
				if(MOUSE_LEFT_PRESSED){
					fric_data.allow_fire=True;
				}
				else if(MOUSE_LEFT_PRESSED == 0){
					fric_data.allow_fire=False;
				}
				}
		}
		else if(MOUSE_RIGHT_PRESSED==1){
			if(fric_data.auto_shoot_fsm.current == &auto_shoot_off)
			fric_data.auto_shoot_fsm.next = &auto_shoot_on;
		}


			if(MOUSE_MOVE_X>X_MOVE_GATE || MOUSE_MOVE_X<-X_MOVE_GATE){
				gimbal_data.gimbal_control[2].angle_set_buff-=(float)(MOUSE_MOVE_X+X_MOVE_GATE)*X_SENS_ANGLE;
			}
			if(gimbal_data.gimbal_control[2].angle_set_buff>180.0f){
				gimbal_data.gimbal_control[2].angle_set_buff-=360.0f;
			}
			else if(gimbal_data.gimbal_control[2].angle_set_buff<-180.0f){
				gimbal_data.gimbal_control[2].angle_set_buff+=360.0f;
			}

			if(MOUSE_MOVE_Y>Y_MOVE_GATE || MOUSE_MOVE_Y<-Y_MOVE_GATE){
				gimbal_data.gimbal_control[PITCH_UP].angle_set_buff+=(float)(MOUSE_MOVE_Y+Y_MOVE_GATE)*Y_SENS_ANGLE;
			}
			if(gimbal_data.gimbal_control[PITCH_UP].angle_set_buff>44.0f){
				gimbal_data.gimbal_control[PITCH_UP].angle_set_buff=44.0f;
			}
			else if(gimbal_data.gimbal_control[PITCH_UP].angle_set_buff<-34.0f){
				gimbal_data.gimbal_control[PITCH_UP].angle_set_buff=-34.0f;
			}

			if(fric_data.fric_gear!=FRIC_STOP && gimbal_data.gimbal_mode != GIMBAL_MODE_DISABLE && gimbal_data.gimbal_mode != GIMBAL_MODE_DOWN){
				fric_data.target_speed_rpm=fric_data.basic_speed_rpm;
			}
			else{
				fric_data.target_speed_rpm=0;
			}
						
		if(KEYS_R && !KEYS_R_PAST)
		{
			if(chassis_data.rotate_mode == ROTATE_NORMAL) chassis_data.rotate_mode = ROTATE_SINE;
			else chassis_data.rotate_mode = ROTATE_NORMAL;
		}
		
		if(KEYS_F && !KEYS_F_PAST)
		{
			if(chassis_data.lift_mode != LIFT_UP && !KEYS_CTRL) chassis_data.lift_mode = LIFT_UP;
			else if(chassis_data.lift_mode != LIFT_HALF_UP && KEYS_CTRL) chassis_data.lift_mode = LIFT_HALF_UP;
			else chassis_data.lift_mode = LIFT_DOWN;
		}
		
		if( KEYS_X && KEYS_V)
		{
			vTaskDelay(100);
			__set_FAULTMASK(1); 
			NVIC_SystemReset();
		}

		if(rc_ctrl.rc.s[1] >1&&pitch_down_set[gimbal_data.gimbal_mode] != 0){
        fric_data.target_speed_rpm = fric_data.basic_speed_rpm;// 基础转速
    }
    else{
        fric_data.target_speed_rpm=0;
    }
		
    if(rc_ctrl.rc.ch[0]!=0 || rc_ctrl.rc.ch[1]!=0 || rc_ctrl.rc.ch[2]!=0 || rc_ctrl.rc.ch[3]!=0 || rc_ctrl.rc.ch[4]!=0){
      gimbal_data.ctrl_mode_fsm.next = &rc_ctrl_mode;
    }


}

// 进入切换状态
static void reset_mode_enter(){
	gimbal_data.gimbal_mode_past=gimbal_data.gimbal_mode;
	gimbal_data.gimbal_mode=GIMBAL_MODE_DISABLE;
	chassis_data.chassis_mode=CHASSIS_MODE_DISABLE;
	gimbal_data.gimbal_fsm.next = &gimbal_switch;
	fric_data.auto_shoot_fsm.next = &auto_shoot_off;
}

// 进入切换状态
static void pitch_switch_enter(){
	if(gimbal_data.gimbal_mode == 0)
    gimbal_data.gimbal_control[1].angle_pid.max_out = PITCH_DOWN_POS_MAX_OUT_DOWN;
	else
    gimbal_data.gimbal_control[1].angle_pid.max_out = PITCH_DOWN_POS_MAX_OUT_UP;
		
	gimbal_data.gimbal_control[2].angle_set_buff = gimbal_data.imu_datas.yaw;//偏航目标角 angle_set_buff 重新锁到当前 IMU yaw
}

//切换中的周期执行
static void pitch_switch_run()
{
	if(gimbal_data.gimbal_mode != GIMBAL_MODE_DOWN || fabs(chassis_data.chassis_receive.w_true -1000.0f) < 2.0f)
		ramp_function(&gimbal_data.gimbal_control[1].INS_angle_set,pitch_down_set[gimbal_data.gimbal_mode],
		pitch_down_set[gimbal_data.gimbal_mode] == 0? 0.15f:0.9f,0);//使其缓慢变化，防止突变
		//下俯仰电机（pitch_motor_data[1]）转动时会带动整个上俯仰机构一起转动，因此必须把下俯仰的当前角度折算进去，实时修正上俯仰电机的零点
	  gimbal_data.pitch_motor_data[0].pos_zero = -gimbal_data.pitch_motor_data[1].angle/180.0f*PI + PITCH_POS_ZERO ;   

    if (fabs(gimbal_data.pitch_motor_data[1].angle - pitch_down_set[gimbal_data.gimbal_mode])<10.0f) {
        gimbal_data.gimbal_fsm.next = &gimbal_keep;
			gimbal_data.gimbal_control[1].INS_angle_set = pitch_down_set[gimbal_data.gimbal_mode];
        gimbal_data.pitch_motor_data[0].pos_zero = -pitch_down_set[gimbal_data.gimbal_mode]/180.0f*PI + PITCH_POS_ZERO; 
				//用标准目标角（而不是还有误差的实时角）重算一次 pos_zero
			if(pitch_down_set[gimbal_data.gimbal_mode] == 0){
				chassis_data.lift_mode = LIFT_DOWN;
				chassis_data.rotate_mode = ROTATE_NORMAL;
			}
    }       
}

//退出切换状态时把下俯仰角度环限幅恢复
static void pitch_switch_exit(){

    gimbal_data.gimbal_control[1].angle_pid.max_out = PITCH_DOWN_POS_MAX_OUT_UP;

}

static void FSM_init(){
		//各模式，状态初始化	
    gimbal_keep.mode = GIMBAL_MODE_KEEP;
    gimbal_keep.run = null_func;// 空函数，保持模式无需动作

    gimbal_switch.mode = GIMBAL_SWITCH;
		gimbal_switch.enter = pitch_switch_enter;// 切入时：根据 gimbal_mode 设限幅、对齐 yaw
    gimbal_switch.run = pitch_switch_run;// 运行：用斜坡函数平滑过渡到目标俯仰角

    auto_shoot_on.mode = POWER_ON;
    auto_shoot_on.enter = auto_shoot_enter;
    auto_shoot_on.run =auto_shoot_on_run;
    auto_shoot_on.exit = auto_shoot_exit;

    auto_shoot_off.mode =POWER_OFF;
    auto_shoot_off.run = auto_shoot_off_run;

    rc_ctrl_mode.mode = ROBOT_REMOTE_MODE;
    rc_ctrl_mode.run = ctrl_rc_mode;

    pc_ctrl_mode.mode = ROBOT_PC_MODE;
    pc_ctrl_mode.run = ctrl_pc_mode;//改成pc控制模式
		
		reset_mode.mode = ROBOT_RESET;
		reset_mode.enter = reset_mode_enter;
    reset_mode.run = null_func;//改成pc控制模式ROBOT_RESET
		
		//pid初始化
		PID_init(&gimbal_data.gimbal_control[0].speed_pid,PID_POSITION,pitch_up_speed_pid,PITCH_UP_SPEED_MAX_OUT,PITCH_UP_SPEED_MAX_IOUT);
    PID_init(&gimbal_data.gimbal_control[0].angle_pid,PID_POSITION,pitch_up_pos_pid,PITCH_UP_POS_MAX_OUT,PITCH_UP_POS_MAX_IOUT);
		PID_init(&gimbal_data.gimbal_control[1].speed_pid,PID_POSITION,pitch_down_speed_pid,PITCH_DOWN_SPEED_MAX_OUT,PITCH_DOWN_SPEED_MAX_IOUT);
    PID_init(&gimbal_data.gimbal_control[1].angle_pid,PID_POSITION,pitch_down_pos_pid,PITCH_DOWN_POS_MAX_OUT_UP,PITCH_DOWN_POS_MAX_IOUT);
    PID_init(&gimbal_data.gimbal_control[2].speed_pid,PID_POSITION,yaw_speed_pid,YAW_SPEED_MAX_OUT,YAW_SPEED_MAX_IOUT);
    PID_init(&gimbal_data.gimbal_control[2].angle_pid,PID_POSITION,yaw_pos_pid,YAW_POS_MAX_OUT,YAW_POS_MAX_IOUT);
		
		//设定初始状态
    gimbal_data.gimbal_fsm.current = &gimbal_keep;// 云台上电先“保持”
    gimbal_data.ctrl_mode_fsm.current = &rc_ctrl_mode; // 默认遥控模式
    fric_data.auto_shoot_fsm.current = &auto_shoot_off;// 默认不自动射击
}

void Switch_task(void const * argument){
    FSM_init();
    vTaskDelay(10);

    while(1){
        FSM_Run(&gimbal_data.gimbal_fsm);// 1ms 周期调度云台状态机
        FSM_Run(&fric_data.auto_shoot_fsm);// 调度自动射击状态机
        FSM_Run(&gimbal_data.ctrl_mode_fsm);// 调度控制来源状态机
        vTaskDelay(1);
    }
}
