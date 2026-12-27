#include "bsp_can.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdint.h>
#include <string.h>

CAN_COM_HANDLE_T can_com_handle;
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

void can_filter_init(void)
{
	  CAN_FilterTypeDef can_filter_st;
	  can_filter_st.FilterActivation = ENABLE;           // 使能滤波器
	  can_filter_st.FilterMode = CAN_FILTERMODE_IDMASK;  // 使用掩码模式
	  can_filter_st.FilterScale = CAN_FILTERSCALE_32BIT; // 32位滤波器尺度
	  can_filter_st.FilterIdHigh = 0x0000;               // 滤波器ID高16位
	  can_filter_st.FilterIdLow = 0x0000;                // 滤波器ID低16位
	  can_filter_st.FilterMaskIdHigh = 0x0000;           // 滤波器掩码高16位
	  can_filter_st.FilterMaskIdLow = 0x0000;            // 滤波器掩码低16位
	  can_filter_st.FilterBank = 0;                      // 使用滤波器组0
	  can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO0; // 匹配报文存入FIFO0
    HAL_CAN_ConfigFilter(&hcan1, &can_filter_st);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
	
	CAN_FilterTypeDef can_filter_st2;
	can_filter_st2.FilterActivation = ENABLE;
	can_filter_st2.FilterMode = CAN_FILTERMODE_IDMASK;
	can_filter_st2.FilterScale = CAN_FILTERSCALE_32BIT;
	can_filter_st2.FilterIdHigh = 0x0000;
	can_filter_st2.FilterIdLow = 0x0000;
	can_filter_st2.FilterMaskIdHigh = 0x0000;
	can_filter_st2.FilterMaskIdLow = 0x0000;
	can_filter_st2.FilterFIFOAssignment = CAN_RX_FIFO1;
	can_filter_st2.SlaveStartFilterBank = 14;
	can_filter_st2.FilterBank = 14;
	HAL_CAN_ConfigFilter(&hcan2, &can_filter_st2);
	HAL_CAN_Start(&hcan2);
	HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);
	
}

static uint8_t can_tx_header_equal(const CAN_TxHeaderTypeDef *a, const CAN_TxHeaderTypeDef *b)
{
    return (a->StdId == b->StdId)
        && (a->ExtId == b->ExtId)
        && (a->IDE == b->IDE)
        && (a->RTR == b->RTR)
        && (a->DLC == b->DLC);
}

static void can_send_buff_remove_duplicates(CAN_HandleTypeDef *hcan, const CAN_TxHeaderTypeDef *header)
{
    if (hcan == &hcan1)
    {
        if (can_send_buff_is_empty())
            return;

        uint8_t read = can_com_handle.can_send_buff_head;
        uint8_t write = can_com_handle.can_send_buff_head;
        while (read != can_com_handle.can_send_buff_tail)
        {
            if (!can_tx_header_equal(&can_com_handle.can_send_buff[read].can_tx_message, header))
            {
                if (write != read)
                {
                    can_com_handle.can_send_buff[write] = can_com_handle.can_send_buff[read];
                }
                write = (write + 1) % 20;
            }
            read = (read + 1) % 20;
        }
        can_com_handle.can_send_buff_tail = write;
    }
    else if (hcan == &hcan2)
    {
        if (can_send_buff_is_empty2())
            return;

        uint8_t read = can_com_handle.can_send_buff_head2;
        uint8_t write = can_com_handle.can_send_buff_head2;
        while (read != can_com_handle.can_send_buff_tail2)
        {
            if (!can_tx_header_equal(&can_com_handle.can_send_buff2[read].can_tx_message, header))
            {
                if (write != read)
                {
                    can_com_handle.can_send_buff2[write] = can_com_handle.can_send_buff2[read];
                }
                write = (write + 1) % 20;
            }
            read = (read + 1) % 20;
        }
        can_com_handle.can_send_buff_tail2 = write;
    }
}

// 通用CAN发送函数，纳入邮箱管理
void can_send_msg(CAN_HandleTypeDef *hcan, CAN_TxHeaderTypeDef *header, uint8_t *data)
{
    uint32_t mailbox;
    taskENTER_CRITICAL();
    can_send_buff_remove_duplicates(hcan, header);

    if (hcan == &hcan1)
    {
        while (HAL_CAN_GetTxMailboxesFreeLevel(hcan) > 0 && !can_send_buff_is_empty())
        {
            can_send_buff_t *buff = can_send_buff_dequeue();
            if (!buff)
                break;
            if (HAL_CAN_AddTxMessage(hcan, &buff->can_tx_message, buff->can_tx_data, &buff->send_mail_box) != HAL_OK)
            {
                // 如果发送失败，回退队列头部并退出
                can_com_handle.can_send_buff_head = (can_com_handle.can_send_buff_head == 0) ? 19 : can_com_handle.can_send_buff_head - 1;
                break;
            }
        }
    }
    else if (hcan == &hcan2)
    {					
        while (HAL_CAN_GetTxMailboxesFreeLevel(hcan) > 0 && !can_send_buff_is_empty2())
        {
            can_send_buff_t *buff = can_send_buff_dequeue2();
            if (!buff)
                break;
            if (HAL_CAN_AddTxMessage(hcan, &buff->can_tx_message, buff->can_tx_data, &buff->send_mail_box) != HAL_OK)
            {
                can_com_handle.can_send_buff_head2 = (can_com_handle.can_send_buff_head2 == 0) ? 19 : can_com_handle.can_send_buff_head2 - 1;
                break;
            }
        }
    }

    if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) > 0)
    {
        if (HAL_CAN_AddTxMessage(hcan, header, data, &mailbox) != HAL_OK)
        {
            // 如果直接发送失败，再入队
            can_send_buff_t buff;
            buff.can_tx_message = *header;
            memcpy(buff.can_tx_data, data, 8);
            if (hcan == &hcan1)
            {
                can_send_buff_enqueue(&buff);
            }
            else if (hcan == &hcan2)
            {
                can_send_buff_enqueue2(&buff);
            }
        }
    }
    else
    {
        // 邮箱满，入队
        can_send_buff_t buff;
        buff.can_tx_message = *header;
        memcpy(buff.can_tx_data, data, 8);
        if (hcan == &hcan1)
        {
            can_send_buff_enqueue(&buff);
        }
        else if (hcan == &hcan2)
        {
            can_send_buff_enqueue2(&buff);
        }
    }
    taskEXIT_CRITICAL();
}

//管理 CAN 发送邮箱（Tx Mailbox）状态，处理发送队列/重发。
void can_mailbox_manage(void)
{
    taskENTER_CRITICAL();
		can_com_handle.hcan1_mailbox_free = HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) ;
		can_com_handle.hcan2_mailbox_free = HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) ;

    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0 && !can_send_buff_is_empty())
    {
        can_send_buff_t *buff = can_send_buff_dequeue();
        if (!buff)
            break;
        if (HAL_CAN_AddTxMessage(&hcan1, &buff->can_tx_message, buff->can_tx_data, &buff->send_mail_box) != HAL_OK)
        {
            can_com_handle.can_send_buff_head = (can_com_handle.can_send_buff_head == 0) ? 19 : can_com_handle.can_send_buff_head - 1;
            break;
        }
    }
    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) > 0 && !can_send_buff_is_empty2())
    {
        can_send_buff_t *buff = can_send_buff_dequeue2();
        if (!buff)
            break;
        if (HAL_CAN_AddTxMessage(&hcan2, &buff->can_tx_message, buff->can_tx_data, &buff->send_mail_box) != HAL_OK)
        {
            can_com_handle.can_send_buff_head2 = (can_com_handle.can_send_buff_head2 == 0) ? 19 : can_com_handle.can_send_buff_head2 - 1;
            break;
        }
    }
		
		if(can_com_handle.hcan1_mailbox_free == 0)
		{
			HAL_CAN_Stop(&hcan1);
			__HAL_CAN_RESET_HANDLE_STATE(&hcan1);
			HAL_CAN_Init(&hcan1);
			HAL_CAN_Start(&hcan1);
		}
		if(can_com_handle.hcan2_mailbox_free == 0)
		{
			HAL_CAN_Stop(&hcan2);
			__HAL_CAN_RESET_HANDLE_STATE(&hcan2);
			HAL_CAN_Init(&hcan2);
			HAL_CAN_Start(&hcan2);
		}
		
		
    taskEXIT_CRITICAL();
}

// 检查发送缓冲区是否空
uint8_t can_send_buff_is_empty(void)
{
    return (can_com_handle.can_send_buff_head == can_com_handle.can_send_buff_tail);
}

// 将消息入队
void can_send_buff_enqueue(can_send_buff_t *buff)
{
    if (can_send_buff_is_full())
    {
        // 队列已满时丢弃最旧的数据，确保最新控制帧能够进队
        can_com_handle.can_send_buff_head = (can_com_handle.can_send_buff_head + 1) % 20;
    }
    can_com_handle.can_send_buff[can_com_handle.can_send_buff_tail] = *buff;
    can_com_handle.can_send_buff_tail = (can_com_handle.can_send_buff_tail + 1) % 20;
}

// 从队列出队
can_send_buff_t* can_send_buff_dequeue(void)
{
    if (!can_send_buff_is_empty())
    {
        can_send_buff_t *buff = &can_com_handle.can_send_buff[can_com_handle.can_send_buff_head];
        can_com_handle.can_send_buff_head = (can_com_handle.can_send_buff_head + 1) % 20;
        return buff;
    }
    return NULL;
}

uint8_t can_send_buff_is_full(void)
{
    return ((can_com_handle.can_send_buff_tail + 1) % 20 == can_com_handle.can_send_buff_head);
}


// 检查发送缓冲区是否满 (hcan2)
uint8_t can_send_buff_is_full2(void)
{
    return ((can_com_handle.can_send_buff_tail2 + 1) % 20 == can_com_handle.can_send_buff_head2);
}

// 检查发送缓冲区是否空 (hcan2)
uint8_t can_send_buff_is_empty2(void)
{
    return (can_com_handle.can_send_buff_head2 == can_com_handle.can_send_buff_tail2);
}

// 将消息入队 (hcan2)
void can_send_buff_enqueue2(can_send_buff_t *buff)
{
    if (can_send_buff_is_full2())
    {
        // 队列已满时丢弃最旧的数据，确保最新控制帧能够进队
        can_com_handle.can_send_buff_head2 = (can_com_handle.can_send_buff_head2 + 1) % 20;
    }
    can_com_handle.can_send_buff2[can_com_handle.can_send_buff_tail2] = *buff;
    can_com_handle.can_send_buff_tail2 = (can_com_handle.can_send_buff_tail2 + 1) % 20;
}

// 从队列出队 (hcan2)
can_send_buff_t* can_send_buff_dequeue2(void)
{
    if (!can_send_buff_is_empty2())
    {
        can_send_buff_t *buff = &can_com_handle.can_send_buff2[can_com_handle.can_send_buff_head2];
        can_com_handle.can_send_buff_head2 = (can_com_handle.can_send_buff_head2 + 1) % 20;
        return buff;
    }
    return NULL;
}

void CAN_3508s_Send(int16_t data1,int16_t data2,int16_t data3,int16_t data4)
{
	static CAN_TxHeaderTypeDef  can_tx_message;
	static uint8_t  can_tx_data[8];
	uint32_t send_mail_box;
	can_tx_message.StdId =0x200;
	can_tx_message.IDE = CAN_ID_STD;
	can_tx_message.RTR = CAN_RTR_DATA;
	can_tx_message.DLC = 0x08;
	can_tx_data[0] = data1>>8;
	can_tx_data[1] = data1;
	can_tx_data[2] = data2>>8;
	can_tx_data[3] = data2;
	can_tx_data[4] = data3>>8;
	can_tx_data[5] = data3;
	can_tx_data[6] = data4>>8;
	can_tx_data[7] = data4;

	can_send_msg( &hcan1, &can_tx_message,can_tx_data);
}
