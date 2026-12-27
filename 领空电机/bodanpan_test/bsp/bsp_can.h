#ifndef BSP_CAN_H
#define BSP_CAN_H
#include "struct_typedef.h"
#include "main.h"
#include "can.h"

typedef struct{
	CAN_TxHeaderTypeDef  can_tx_message;
	uint8_t can_tx_data[8];
	uint32_t send_mail_box;
} can_send_buff_t;

typedef struct{
    can_send_buff_t can_send_buff[20];
    uint8_t can_send_buff_head;
    uint8_t can_send_buff_tail;
    can_send_buff_t can_send_buff2[20];  // for hcan2
    uint8_t can_send_buff_head2;
    uint8_t can_send_buff_tail2;
    uint8_t hcan1_mailbox_free;
    uint8_t hcan2_mailbox_free;
}CAN_COM_HANDLE_T;

extern CAN_COM_HANDLE_T can_com_handle;
extern void can_filter_init(void);
extern void CAN_3508s_Send(int16_t data1,int16_t data2,int16_t data3,int16_t data4);
extern void can_send_msg(CAN_HandleTypeDef *hcan, CAN_TxHeaderTypeDef *header, uint8_t *data);
extern void can_mailbox_manage(void);
extern uint8_t can_send_buff_is_full(void);
extern uint8_t can_send_buff_is_empty(void);
extern void can_send_buff_enqueue(can_send_buff_t *buff);
extern can_send_buff_t* can_send_buff_dequeue(void);
extern uint8_t can_send_buff_is_full2(void);
extern uint8_t can_send_buff_is_empty2(void);
extern void can_send_buff_enqueue2(can_send_buff_t *buff);
extern can_send_buff_t* can_send_buff_dequeue2(void);
#endif
