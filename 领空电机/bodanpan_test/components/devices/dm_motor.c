#include "dm_motor.h"
#include "configs.h"
#include "math.h"
#include "arm_math.h"
#include "bsp_can.h"

CAN_TxHeaderTypeDef dm_tx_header;
	
float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    /// converts unsigned int to float, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}

int float_to_uint(float x, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return (int) ((x-offset)*((float)((1<<bits)-1))/span);
}

float gravity_compensate(float pitch)
{
    return 0.000105f*pow(pitch,2)+0.1012f*pitch+0.4f;
}

float rpm_to_rads(float rpm)
{
	return (rpm*2*PI)/(60.0f);
}


//生成达妙电机控制帧
//_torq为前馈转矩，如果前4个变量值都给0（不调用达妙电机内部功能），则直接为电流值
uint8_t* ctrl_motor(float _pos, float _vel,float _KP, float _KD, float _torq)//can2
{
	static uint8_t TX[8]={0x00};
	uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;
	pos_tmp = float_to_uint(_pos, POS_MIN, POS_MAX, 16);
	vel_tmp = float_to_uint(_vel, -45, 45, 12);
	kp_tmp = float_to_uint(_KP, KP_MIN, KP_MAX, 12);
	kd_tmp = float_to_uint(_KD, KD_MIN, KD_MAX, 12);
	tor_tmp = float_to_uint(_torq, T_MIN, T_MAX, 12);
	
	TX[0] = (uint8_t)(pos_tmp >> 8);
	TX[1] = (uint8_t)pos_tmp;
	TX[2] = (uint8_t)(vel_tmp >> 4);
	TX[3] = (uint8_t)((vel_tmp&0xF)<<4)|(kp_tmp>>8);
	TX[4] = (uint8_t)kp_tmp;
	TX[5] = (uint8_t)(kd_tmp >> 4);
	TX[6] = (uint8_t)((kd_tmp&0xF)<<4)|(tor_tmp>>8);
	TX[7] = (uint8_t)tor_tmp;

	return TX;
}

void get_dm_measure(DM_motor_data_t* motor_data,uint8_t* rx_data)
{	
	
	motor_data->p_int=((rx_data[1]<<8 | rx_data[2]));
	motor_data->ecd_f=(float)motor_data->p_int;

	motor_data->id=rx_data[0]&0x01;
	motor_data->err=rx_data[0]>>4;
	motor_data->last_p_int=motor_data->p_int;

	motor_data->v_int=(rx_data[3]<<4 | rx_data[4]>>4);
	motor_data->t_int=(((rx_data[4]&0xF)<<8)|(rx_data[5]));
	motor_data->pos=uint_to_float(motor_data->p_int,POS_MIN,POS_MAX,16);
	motor_data->vel=uint_to_float(motor_data->v_int,SPD_MIN,SPD_MAX,12);
	motor_data->toq=uint_to_float(motor_data->t_int,T_MIN,T_MAX,12);
	motor_data->p_der=motor_data->p_int-motor_data->last_p_int;
	motor_data->Tmos=rx_data[6];
	motor_data->Tcoil=rx_data[7];
	
	motor_data->angle = (motor_data->pos_zero - motor_data->pos)/PI *180.0f;
	
	motor_data->lost_cnt=0;
}


float Inferior_arc_treatment(float ref,float set,float max)
{
    if(ref-set>max/2){
        return ref-max;
    }
    else if(ref-set<-max/2)
    {
        return ref+max;
    }
    else{
        return ref;
    }
}

//Ê¹ÄÜ
void enable_DM()
{
	CAN_TxHeaderTypeDef dm_tx_header;
	uint8_t TX[8]={0x00};
	dm_tx_header.StdId=0x001;
  dm_tx_header.DLC=0x08;
	dm_tx_header.ExtId= CAN_ID_STD;
  dm_tx_header.RTR=CAN_RTR_DATA;    
	TX[0] = 0xff;
	TX[1] = 0xff;
	TX[2] = 0xff;
	TX[3] = 0xff;
	TX[4] = 0xff;
	TX[5] = 0xff;
	TX[6] = 0xff;
	TX[7] = 0xfc;
	can_send_msg(&hcan1, &dm_tx_header, TX);
	dm_tx_header.StdId=0x002;
	can_send_msg(&hcan1, &dm_tx_header, TX);
}

void disable_DM(uint16_t motor_id)
{
	CAN_TxHeaderTypeDef dm_tx_header;
	uint8_t TX[8]={0x00};
	uint32_t mailbox1;
	dm_tx_header.StdId=motor_id;
  dm_tx_header.DLC=0x08;
	dm_tx_header.ExtId= CAN_ID_STD;
  dm_tx_header.RTR=CAN_RTR_DATA; 
	
	TX[0] = 0xff;
	TX[1] = 0xff;
	TX[2] = 0xff;
  TX[3] = 0xff;
	TX[4] = 0xff;
	TX[5] = 0xff;
	TX[6] = 0xff;
	TX[7] = 0xfd;

	can_send_msg(&hcan1, &dm_tx_header, TX);
}










