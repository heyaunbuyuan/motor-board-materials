#ifndef COMMUNICATE_TASK_H
#define COMMUNICATE_TASK_H

#include "main.h"
#include "stdlib.h"
#include "configs.h"
#include "robot_message.h"
#include "referee.h"
#include "protocol.h"
#include "usart.h"

#define REFEREE_USART_RX_BUF_LENGHT 512
#define REFEREE_FIFO_BUF_LENGTH     1024

#define ROBOT_ID_MYSELF Robot_ID_Red_Hero


extern nuc_transmit_data_t 	nuc_transmit_data;
extern nuc_receive_data_t	nuc_receive_data;

/* ����ϵͳ����˫������ */
extern uint8_t Referee_Buffer[2][REFEREE_USART_RX_BUF_LENGHT];

/* ����ϵͳ�������ݶ��� */
extern fifo_s_t Referee_FIFO;
extern uint8_t Referee_FIFO_Buffer[REFEREE_FIFO_BUF_LENGTH];

/* protocol�������ṹ�� */
extern unpack_data_t Referee_Unpack_OBJ;

extern	void USART6_IRQHandler_1(void);


#endif
