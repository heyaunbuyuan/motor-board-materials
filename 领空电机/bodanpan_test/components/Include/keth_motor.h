#ifndef _KETH_MOTOR_H
#define _KETH_MOTOR_H
#include "main.h"
//#include "can.h"
#include "struct_typedef.h"

#define KETH_MOTOR_CAN hcan2
#define KETH_MOTOR_ID 0x01                    
#define KETH_CAN_ID (0x140 + KETH_MOTOR_ID)   
//
//��ص��
//
typedef enum
{
		MOTOR_ENABLE = 0x88,         
    MOTOR_DISABLE = 0x80,        
    MOTOR_STOP = 0x81,           
    MOTOR_CURRENT_MODE = 0xA1,   
    MOTOR_SPEED_MODE = 0xA2,     // �ٶȱջ�����ģʽ
    MOTOR_ECD_MODE = 0xA3,     // λ�ñջ�����ģʽ

    MOTOR_MULTI_TURN_POSITION_MODE1 = 0xA3,  // ��Ȧλ�ÿ���ģʽ1
    MOTOR_MULTI_TURN_POSITION_MODE2 = 0xA4,  // ��Ȧλ�ÿ���ģʽ2�����ٶ����ƣ�
    MOTOR_SINGLE_TURN_POSITION_MODE1 = 0xA5, // ��Ȧλ�ÿ���ģʽ1
    MOTOR_SINGLE_TURN_POSITION_MODE2 = 0xA6, // ��Ȧλ�ÿ���ģʽ2�����ٶ����ƣ�
    MOTOR_INCREMENT_POSITION_MODE1 = 0xA7,   // ����λ�ÿ���ģʽ1
    MOTOR_INCREMENT_POSITION_MODE2 = 0xA8,   // ����λ�ÿ���ģʽ2�����ٶ����ƣ�

    MOTOR_IMU_MODE = 0xA9,       // ������ֵ���ģ�?
} Motor_mode;

// �������״�?��־λ
typedef enum
{
    ERROR_UNDER_VOLTAGE = 0x01,      // Ƿѹ����
    ERROR_OVER_VOLTAGE = 0x02,       // ��ѹ����
    ERROR_DRIVER_TEMP = 0x04,        // ��������
    ERROR_MOTOR_TEMP = 0x08,         // �������?
    ERROR_OVER_CURRENT = 0x10,       // ��������
    ERROR_SHORT_CIRCUIT = 0x20,      // ��·����
    ERROR_STALL = 0x40,              // ��ת����
    ERROR_LOST_INPUT = 0x80,         // �����źŶ�ʧ
} Motor_error_state;

// KETH������ݽṹ��?
typedef struct
{
    uint8_t command_type;    
    uint16_t ecd;             
    int16_t speed_dps;        
    int16_t given_current;    
    uint8_t temperate;        
    uint16_t last_ecd;        
    Motor_mode motor_mode;    
    float single_turn_angle; 
    float angle;
	float angle_zero;	
    uint8_t lost_cnt;
} keth_motor_data_t;//�����������


// ���ݽ�������
void get_keth_measure(keth_motor_data_t* data, uint8_t* rx_data); // 겿ص���������ݽ���?
void get_keth_single_turn_angle(keth_motor_data_t* data, uint8_t* rx_data); // 겿ص����Ȧ�Ƕ����ݽ���?

// ���ƺ���
uint8_t* keth_current_control(int16_t iqControl); // 0xA1ת�ص�������
void keth_speed_control(float speed_dps, int16_t iqControl, uint32_t motor_id); // 0xA2�ٶȱջ�����
void keth_single_turn_position_control1(uint8_t direction, float angle_degree, uint32_t motor_id); // 0xA5��Ȧλ�ÿ���ģʽ1
void keth_single_turn_position_control2(uint8_t direction, float angle_degree, uint16_t max_speed_dps, uint32_t motor_id); // 0xA6��Ȧλ�ÿ���ģʽ2�����ٶ����ƣ�

// ״̬��ȡ����
void keth_read_status(uint32_t motor_id);  // 0x9C��ȡ���״�?
void keth_read_single_turn_angle(uint32_t motor_id); // 0x94��ȡ��Ȧ�Ƕ�

// ���״�?����
void keth_motor_enable(uint32_t motor_id);  // 0x88���ʹ��?
void keth_motor_disable(uint32_t motor_id); // 0x80���ʧ��?
void keth_motor_stop(uint32_t motor_id);    // 0x81���ͣ�?
void keth_clear_errors(uint32_t motor_id);  // 0x9B�������״�?

#endif
