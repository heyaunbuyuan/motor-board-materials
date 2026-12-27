#ifndef DM_MOTOR_H
#define DM_MOTOR_H
#include "keth_motor.h"
#include "cmsis_os.h"
#include "main.h"
#include "pid.h"


#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 50.0f
#define POS_MIN -3.141593f
#define POS_MAX 3.141593f
#define SPD_MIN -45.0f//45
#define SPD_MAX 45.0f
#define T_MIN -18.0f
#define T_MAX 18.0f
#define I_MIN -30.0f
#define I_MAX 30.0f

typedef struct{
	int id;
	int state;
	int p_int;
	int v_int;
	int t_int;
	int kp_int;
	int kd_int;
	int last_p_int;
	int p_der;
	float pos;
	float vel;
	float toq;
	float Kp;
	float Kd;
	float Tmos;
	float Tcoil;
	float vel_com;
	uint8_t err;
	//电机反馈值
	
	float ecd_f;
	float pos_zero;
	float angle;
	
	Motor_mode motor_mode;
	uint8_t lost_cnt;
	//主控标定/计算值
	
}DM_motor_data_t;

void get_dm_measure(DM_motor_data_t* motor_data,uint8_t* rx_data);
float uint_to_float(int x_int, float x_min, float x_max, int bits);
int float_to_uint(float x, float x_min, float x_max, int bits);
void enable_DM();
uint8_t* ctrl_motor(float _pos, float _vel,float _KP, float _KD, float _torq);
void disable_DM(uint16_t motor_id);
void DM_run_speed(void);
void DM_run_pos(void);
void dm_clear_error(void);
float rpm_to_rads(float rpm);
//void know_kb(void);
//void ang_to_enc(void);
//void enc_to_ang(void);
//double get_abs(double a);

#endif

