#include "can_transmit_manage.h"

Can_msg_queue_t Can_msg_queue_can1,Can_msg_queue_can2;

void QUEUE_init(Can_msg_queue_t* Can_msg_q,uint8_t max_send_num_one_time)
{
    Can_msg_q->lengths=0;//����
    Can_msg_q->now_place=0;
    Can_msg_q->max_send_num_one_time=max_send_num_one_time;//1s��෢�͵�can����
}

void Can_msg_queue_addmsg(Can_msg_queue_t* Can_msg_q,Can_msg_t Can_msg)
{
    if(Can_msg_q->lengths<MAX_DATA_SIZE){//��can_msg���������ӽ�can_msg_q
            if(num_in_list_dect(Can_msg.msg_id,Can_msg_q->idlist,Can_msg_q->lengths)==0){
                memcpy(&Can_msg_q->msgs[Can_msg_q->lengths],&Can_msg,sizeof(Can_msg));
                Can_msg_q->idlist[Can_msg_q->lengths]=Can_msg.msg_id;
                Can_msg_q->lengths++;
            }
    }
}

Can_msg_t create_can_msg(CAN_HandleTypeDef *hcan,uint16_t id,uint8_t *txdata,uint8_t msg_ide)//����һ��msg������
{
    Can_msg_t temp_msg;
    temp_msg.id=id;
    temp_msg.msg_id=msg_ide;
    memcpy(&temp_msg.hcan,hcan,sizeof(*hcan));
	for(int i=0;i<8;i++){
		temp_msg.Tx_Data[i]=txdata[i];
	}
    return temp_msg;
}

void queue_msg_handle(Can_msg_queue_t *Can_msg_q)//������
{
    HAL_StatusTypeDef ret_status;
    for(int j=0;j<Can_msg_q->max_send_num_one_time;j++){
        if(Can_msg_q->lengths!=0){
            ret_status=Can_send(&Can_msg_q->msgs[0]);
            if(ret_status==HAL_OK){
                for(int i=0;i<Can_msg_q->lengths-1;i++){
                    memcpy(&Can_msg_q->msgs[i],&Can_msg_q->msgs[i+1],sizeof(Can_msg_q->msgs[i+1]));
                    Can_msg_q->idlist[i]=Can_msg_q->idlist[i+1];
                }
                Can_msg_q->lengths--;
            }
            else if(ret_status==HAL_ERROR){
                Can_msg_t temp_msg;
                memcpy(&temp_msg,&Can_msg_q->msgs[0],sizeof(Can_msg_q->msgs[0]));
                for(int i=0;i<Can_msg_q->lengths-1;i++){
                    memcpy(&Can_msg_q->msgs[i],&Can_msg_q->msgs[i+1],sizeof(Can_msg_q->msgs[i+1]));
                    Can_msg_q->idlist[i]=Can_msg_q->idlist[i+1];
                }
                memcpy(&Can_msg_q->msgs[Can_msg_q->lengths-1],&temp_msg,sizeof(temp_msg));
            }
        }
    }
}

HAL_StatusTypeDef Can_send(Can_msg_t *Can_msg)//can���ͺ���
{
    HAL_StatusTypeDef status;

    uint8_t TX_Data[8];
		uint32_t send_mail_box;
		CAN_TxHeaderTypeDef Tx_Msg;//�ٷ�����can����Ľṹ��

    Tx_Msg.StdId=Can_msg->id;
    Tx_Msg.IDE=CAN_ID_STD;		  
	Tx_Msg.RTR=CAN_RTR_DATA;		  
	Tx_Msg.DLC=8;

    for(int i=0;i<8;i++){
        TX_Data[i]=Can_msg->Tx_Data[i];
    }

    status=HAL_CAN_AddTxMessage(&Can_msg->hcan,&Tx_Msg, TX_Data, &send_mail_box);

    return status;
}

uint8_t num_in_list_dect(uint8_t dect_id,uint8_t *dect_list,uint8_t lengths)
{
    uint8_t re=0;
    for(int i=0;i<lengths;i++){
        if(dect_list[i]==dect_id){
            re=1;
        }
    }
    return re;
}
