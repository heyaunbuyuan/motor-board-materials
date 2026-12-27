#include "keth_motor.h"
#include "can_transmit_manage.h"
#include "bsp_can.h"
// 全局电机实例对象

/** 瓴控电机常用数据解析
 * @param data 电机数据结构体指针
 * @param rx_data CAN接收到的8字节数据
 * @detail 解析电机反馈数据，包含：
 * - 控制模式
 * - 电机温度
 * - 转矩电流/输出功率(iq:MF、MG系列，power:MS系列)
 * - 电机转速
 * - 编码器位置
 */
void get_keth_measure(keth_motor_data_t* data, uint8_t* rx_data)
{ 
    data->last_ecd = data->ecd;
    data->command_type = rx_data[0];
    data->temperate = rx_data[1];
    data->given_current = (int16_t)((rx_data[3] << 8) | rx_data[2]);
    data->speed_dps = (int16_t)((rx_data[5] << 8) | rx_data[4]);
    data->ecd = (uint16_t)((rx_data[7] << 8) | rx_data[6]);
    data->angle=((float)data->ecd/65535.0f)*360.0f-180.0f-data->angle_zero;//将机械角度转换为角度
    data->lost_cnt = 0;
}

/**
 * @brief 瓴控电机单圈角度数据解析
 * @param data 电机数据结构体指针
 * @param rx_data CAN接收到的8字节数据
 */
void get_keth_single_turn_angle(keth_motor_data_t* data, uint8_t* rx_data)
{
    uint32_t angle = 0;
	
	data->command_type = rx_data[0];
	angle = (uint32_t)((rx_data[7] << 24) | (rx_data[6] << 16) |  (rx_data[5] << 8) | rx_data[4]);
    data->single_turn_angle = (float)(angle / 100.00f);
}

/**
 * @brief 0xA1转矩电流控制
 * @param iqControl 目标电流, 范围：-2048~2048 (对应MF系列 -16.5A~16.5A，MG系列 -33A~33A)
 * @param motor_id 标准ID, 0x140 + 电机ID
 */
uint8_t* keth_current_control(int16_t iqControl)
{
    static uint8_t data[8] = {0};
 
    data[0] = 0xA1;
    data[4] = (uint8_t)(iqControl & 0xFF);        // 低字节
    data[5] = (uint8_t)((iqControl >> 8) & 0xFF); // 高字节   
    
		return data;
		
}

float global_watch[10];

/**
 * @brief 0xA2速度闭环控制
 * @param speed_dps 目标速度，单位度/秒
 * @param iqControl 转矩电流限制，范围：-2048~2048 (对应MF系列 -16.5A~16.5A，MG系列 -33A~33A)
 * @param motor_id 标准ID, 0x140 + 电机ID
 */
void keth_speed_control(float speed_dps, int16_t iqControl, uint32_t motor_id)
{
    static CAN_TxHeaderTypeDef tx_header;
    static uint8_t data[8] = {0};
    uint32_t mailbox;

    // 速度值转换：dps -> 控制值(0.01dps/LSB)
    int32_t speed_control = (int32_t)(speed_dps * 100);
    
    data[0] = 0xA2;
    data[2] = (uint8_t)(iqControl & 0xFF);             // 转矩限制低字节
    data[3] = (uint8_t)((iqControl >> 8) & 0xFF);      // 转矩限制高字节
    data[4] = (uint8_t)(speed_control & 0xFF);         // 低字节
    data[5] = (uint8_t)((speed_control >> 8) & 0xFF);  // 次低字节
    data[6] = (uint8_t)((speed_control >> 16) & 0xFF); // 次高字节
    data[7] = (uint8_t)((speed_control >> 24) & 0xFF); // 高字节
    
    tx_header.StdId = motor_id;
    tx_header.ExtId = 0;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = 0x08;
		
		global_watch[0] = motor_id;
		
		//can_send_msg(&hcan2, &tx_header, data);
		can_send_msg(&hcan1, &tx_header, data);
    
//	Can_msg_queue_addmsg(&Can_msg_queue_can1,create_can_msg(&hcan2,0x142,data,2));
}

/**
 * @brief 0xA5单圈位置控制模式1
 * @param direction 转动方向0-顺时针，1-逆时针
 * @param angle_degree 目标角度，单位度 (范围: 0 - (360*100*减速比-1)/100)
 * @param motor_id 标准ID, 0x140 + 电机ID
 */
void keth_single_turn_position_control1(uint8_t direction, float angle_degree, uint32_t motor_id)
{
    static CAN_TxHeaderTypeDef tx_header;
    static uint8_t data[8] = {0};
    uint32_t mailbox;
    
	uint32_t angleControl = (uint32_t)(angle_degree * 100);
	
    data[0] = 0xA5;
    data[1] = direction;
    data[4] = (uint8_t)(angleControl & 0xFF);         // 低字节
    data[5] = (uint8_t)((angleControl >> 8) & 0xFF);  // 次低字节
    data[6] = (uint8_t)((angleControl >> 16) & 0xFF); // 次高字节
    data[7] = (uint8_t)((angleControl >> 24) & 0xFF); // 高字节
    
    tx_header.StdId = motor_id;
    tx_header.ExtId = 0;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;  
    tx_header.DLC = 0x08;
    
    can_send_msg(&KETH_MOTOR_CAN, &tx_header, data);
}

/**
 * @brief 0xA6单圈位置控制模式2（带速度限制）
 * @param direction 转动方向0-顺时针，1-逆时针
 * @param angle_degree  目标角度，单位度 (范围: 0 - (360*100*减速比-1)/100)
 * @param max_speed_dps 最大速度限制，单位度/秒
 * @param motor_id 标准ID, 0x140 + 电机ID
 */
void keth_single_turn_position_control2(uint8_t direction, float angle_degree, uint16_t max_speed_dps, uint32_t motor_id)
{
    static CAN_TxHeaderTypeDef tx_header;
    static uint8_t data[8] = {0};
    uint32_t mailbox;
    
	uint32_t angleControl = (uint32_t)(angle_degree * 100);
	
    data[0] = 0xA6;
    data[1] = direction;
    data[2] = (uint8_t)(max_speed_dps & 0xFF);        // 速度限制低字节
    data[3] = (uint8_t)((max_speed_dps >> 8) & 0xFF); // 速度限制高字节
    data[4] = (uint8_t)(angleControl & 0xFF);         // 低字节
    data[5] = (uint8_t)((angleControl >> 8) & 0xFF);  // 次低字节
    data[6] = (uint8_t)((angleControl >> 16) & 0xFF); // 次高字节
    data[7] = (uint8_t)((angleControl >> 24) & 0xFF); // 高字节
    
    tx_header.StdId = motor_id;
    tx_header.ExtId = 0;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;  
    tx_header.DLC = 0x08;
    
    can_send_msg(&KETH_MOTOR_CAN, &tx_header, data);
}

/**
 * @brief 0x9C读取电机状态
 * @param motor_id 标准ID, 0x140 + 电机ID
 */
void keth_read_status(uint32_t motor_id)
{
    static CAN_TxHeaderTypeDef tx_header;
    static uint8_t data[8] = {0x9C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint32_t mailbox;
    
    tx_header.StdId = motor_id;
    tx_header.ExtId = 0;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = 0x08;
    
    can_send_msg(&KETH_MOTOR_CAN, &tx_header, data);
}

/**
 * @brief 0x94读取单圈角度
 * @param motor_id 标准ID, 0x140 + 电机ID
 */
void keth_read_single_turn_angle(uint32_t motor_id)
{
    static CAN_TxHeaderTypeDef tx_header;
    static uint8_t data[8] = {0x94, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint32_t mailbox;
    
    tx_header.StdId = motor_id;
    tx_header.ExtId = 0;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = 0x08;
    
    can_send_msg(&KETH_MOTOR_CAN, &tx_header, data);
}

/**
 * @brief 0x88电机使能
 * @param motor_id 标准ID, 0x140 + 电机ID
 */
void keth_motor_enable(uint32_t motor_id)
{
    static CAN_TxHeaderTypeDef tx_header;
    static uint8_t data[8] = {0x88, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint32_t mailbox;
    
    tx_header.StdId = motor_id;
    tx_header.ExtId = 0;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;   
    tx_header.DLC = 0x08;
		
		//can_send_msg(&hcan2, &tx_header, data);
		can_send_msg(&hcan1, &tx_header, data);
}

/**
 * @brief 0x80电机失能
 * @param motor_id 标准ID, 0x140 + 电机ID
 */
void keth_motor_disable(uint32_t motor_id)
{
    static CAN_TxHeaderTypeDef tx_header;
    static uint8_t data[8] = {0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint32_t mailbox;
    
    tx_header.StdId = motor_id;
    tx_header.ExtId = 0;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = 0x08;
    
    can_send_msg(&KETH_MOTOR_CAN, &tx_header, data);
}

/**
 * @brief 0x81电机停止
 * @param motor_id 标准ID, 0x140 + 电机ID
 */
void keth_motor_stop(uint32_t motor_id)
{
    static CAN_TxHeaderTypeDef tx_header;
    static uint8_t data[8] = {0x81, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint32_t mailbox;
    
    tx_header.StdId = motor_id;
    tx_header.ExtId = 0;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;  
    tx_header.DLC = 0x08;
    
    can_send_msg(&KETH_MOTOR_CAN, &tx_header, data);
}

/**
 * @brief 0x9B清除错误状态
 * @param motor_id 标准ID, 0x140 + 电机ID
 */
void keth_clear_errors(uint32_t motor_id)
{
    static CAN_TxHeaderTypeDef tx_header;
    static uint8_t data[8] = {0x9B, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint32_t mailbox;
    
    tx_header.StdId = motor_id;
    tx_header.ExtId = 0;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = 0x08;
    
    can_send_msg(&KETH_MOTOR_CAN, &tx_header, data);
}
