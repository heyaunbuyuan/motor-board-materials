#ifndef CAN_TRANSMIT_MANAGE_H
#define CAN_TRANSMIT_MANAGE_H

#include "main.h"
#include "bsp_can.h"
#include "stdlib.h"
#include "string.h"

#define MAX_DATA_SIZE 50

typedef struct{
    CAN_HandleTypeDef hcan;//can��ʶ
    uint16_t id;//can id
    uint8_t Tx_Data[8];// ���͵�����
    uint8_t msg_id;
}Can_msg_t;

typedef struct{
    Can_msg_t msgs[MAX_DATA_SIZE];
    uint8_t now_place;
    uint8_t lengths;
    uint8_t idlist[MAX_DATA_SIZE];
    uint8_t max_send_num_one_time;
}Can_msg_queue_t;

extern Can_msg_queue_t Can_msg_queue_can1,Can_msg_queue_can2;

void QUEUE_init(Can_msg_queue_t* Can_msg_q,uint8_t max_send_num_one_time);
void Can_msg_queue_addmsg(Can_msg_queue_t* Can_msg_q,Can_msg_t Can_msg);
Can_msg_t create_can_msg(CAN_HandleTypeDef* hcan,uint16_t id,uint8_t *txdata,uint8_t msg_ide);
HAL_StatusTypeDef Can_send(Can_msg_t *Can_msg);
void queue_msg_handle(Can_msg_queue_t *Can_msg_q);
uint8_t num_in_list_dect(uint8_t dect_id,uint8_t *dect_list,uint8_t lengths);

#endif
