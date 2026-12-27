#include "Communicate_task.h"
#include "Referee.h"
#include "can.h"
#include "configs.h"
#include "dm_motor.h"
#include "bsp_can.h"
#include <stdint.h>
#include "remote_control.h"


/* Private define ------------------------------------------------------------*/
#define Max(a,b) ((a) > (b) ? (a) : (b))
/* Private variables ---------------------------------------------------------*/
uint8_t buff[30];
uint8_t Referee_Buffer[2][REFEREE_USART_RX_BUF_LENGHT];
extern DMA_HandleTypeDef hdma_usart6_rx;
extern DMA_HandleTypeDef hdma_usart6_tx;
CAN_RxHeaderTypeDef rx_header;
uint8_t rx_data[8];
uint8_t cnt;
CAN_RxHeaderTypeDef rx_header2;
uint8_t rx_data2[8];

fifo_s_t Referee_FIFO;
uint8_t Referee_FIFO_Buffer[REFEREE_FIFO_BUF_LENGTH];
unpack_data_t Referee_Unpack_OBJ;
typedef union
{
    float f;
    uint32_t u32;
    uint8_t bytes[4];
} FloatUnion;

//字节转float
float bytes_to_float(uint8_t* bytes)
{
    FloatUnion fu;
    fu.bytes[0] = *bytes;
    fu.bytes[1] = *(bytes+1);
    fu.bytes[2] = *(bytes+2);
    fu.bytes[3] = *(bytes+3);
    return fu.f;
}

// float转字节
void float_to_bytes(float value, uint8_t* bytes)
{
    FloatUnion fu;
    fu.f = value;
    *bytes = fu.bytes[0];
    *(bytes+1) = fu.bytes[1];
    *(bytes+2) = fu.bytes[2];
    *(bytes+3) = fu.bytes[3];
}

//can发送初始化
void can_send_init(can_send_buff_t* can_send_buff, uint32_t std_id)
{
	can_send_buff->can_tx_message.StdId = std_id;
	can_send_buff->can_tx_message.ExtId = 0;
	can_send_buff->can_tx_message.IDE = CAN_ID_STD;
	can_send_buff->can_tx_message.RTR = CAN_RTR_DATA;
	can_send_buff->can_tx_message.DLC = 0x08;
}


//解析底盘传来的数据1
void chassis_receive_1(chassis_receive_t* chassis_receive, uint8_t* bytes)
{	
		chassis_receive->robot_id = bytes[0];
	
		chassis_receive->power_data.GB_power = (bytes[1]>>3 == 1) ? POWER_ON : POWER_OFF;
		chassis_receive->power_data.GB_power_past = ((bytes[1]>>2 & 0x01) == 1) ? POWER_ON : POWER_OFF;
		chassis_receive->power_data.AB_power = ((bytes[1]>>1 & 0x01) == 1) ? POWER_ON : POWER_OFF;
		chassis_receive->power_data.AB_power_past = ((bytes[1] & 0x01) == 1) ? POWER_ON : POWER_OFF;
								
		chassis_receive->shooter_17mm_1_barrel_heat = bytes[2] << 8 | bytes[3] ;
		chassis_receive->shooter_barrel_heat_limit = bytes[4] << 8 | bytes[5];
		chassis_receive->shooter_barrel_cooling_value = bytes[6] << 8 | bytes[7];
	
}

//解析底盘传来的数据2
void chassis_receive_2(chassis_receive_t* chassis_receive, uint8_t* bytes)
  {
      chassis_receive->receive_lost_cnt = 0;          // 收到数据就清零失联计数
      chassis_receive->w_last = chassis_receive->w;
      chassis_receive->w = bytes_to_float(bytes);

      if(chassis_receive->w == 0.0f){                  // 新增 w_true 逻辑
          if(chassis_receive->w_last != 0.0f)
              chassis_receive->w_true = chassis_receive->w_last;
      }
      else
          chassis_receive->w_true = chassis_receive->w;
  }
//看门狗，检测多久没收到新数据
void cnt_update(void)
{
	if(cnt<200) cnt++;
	
	if(gimbal_data.yaw_motor_data.lost_cnt<200) gimbal_data.yaw_motor_data.lost_cnt ++;
	if(gimbal_data.pitch_motor_data[0].lost_cnt<200) gimbal_data.pitch_motor_data[0].lost_cnt ++;
	if(gimbal_data.pitch_motor_data[1].lost_cnt<200) gimbal_data.pitch_motor_data[1].lost_cnt ++;
	if(fric_data.fric_motor_data[0].lost_cnt<200) fric_data.fric_motor_data[0].lost_cnt ++;
	if(fric_data.fric_motor_data[1].lost_cnt<200) fric_data.fric_motor_data[1].lost_cnt ++;
	if(fric_data.dial_motor_data.lost_cnt<200) fric_data.dial_motor_data.lost_cnt ++;
	if( rc_ctrl.lost_cnt<200) rc_ctrl.lost_cnt ++;
	if(chassis_data.chassis_receive.receive_lost_cnt<200) chassis_data.chassis_receive.receive_lost_cnt++;
	
}//电机丢失重启暂时没搬过来（）

//底盘数据发送
void chassis_send_data_update()
{
	static CAN_TxHeaderTypeDef tx_header;
	uint32_t mailbox;
	uint8_t chassis_send[8]={0};
	if(chassis_data.chassis_receive.receive_lost_cnt >20)
		chassis_data.chassis_reset =1;
	chassis_send[0]= chassis_data.chassis_v_x;
	chassis_send[1]= chassis_data.chassis_v_y;
	chassis_send[2]= chassis_data.chassis_v_w;
	chassis_send[3]= chassis_data.chassis_reset<<5|(chassis_data.chassis_mode == CHASSIS_MODE_DISABLE? 0 : chassis_data.rotate_mode)
	<< 4| (chassis_data.chassis_mode == CHASSIS_MODE_DISABLE? 0 : chassis_data.lift_mode) << 2 | chassis_data.chassis_mode ;

	float_to_bytes(nuc_receive_data.aim_data_received.top_ampl,chassis_send+4);
	

	tx_header.StdId = 0x301;
	tx_header.ExtId = 0;
  tx_header.IDE = CAN_ID_STD;
  tx_header.RTR = CAN_RTR_DATA;
  tx_header.DLC = 0x08;
	chassis_data.chassis_reset =0;
	can_send_msg(&hcan2, &tx_header, chassis_send);
}


void Communicate_task(void const * argument)
{
		chassis_data.chassis_receive.w_true=0.0f;
		Referee_StructInit();//初始化裁判系统数据结构
    Referee_UARTInit(Referee_Buffer[0], Referee_Buffer[1], REFEREE_USART_RX_BUF_LENGHT);// 配置裁判系统串口（UART6）+ DMA 接收缓冲
    fifo_s_init(&Referee_FIFO, Referee_FIFO_Buffer, REFEREE_FIFO_BUF_LENGTH);//初始化裁判数据的 FIFO 环形缓冲区，用于 DMA 收数后暂存
		cmd_id_init();//初始化命令队列
		cmd_id_task_create(GIMBAL_AND_CONFIG_SEND_ID,999);//注册一个要周期性发送给 NUC 的指令 ID（云台+配置信息），999Hz 频率
	  vTaskDelay(300);
		while(1)
		{
			if(cnt%10==0)
				chassis_send_data_update();
			Referee_UnpackFifoData(&Referee_Unpack_OBJ, &Referee_FIFO);//从裁判系统 FIFO 里取数据并按 RoboMaster 裁判系统协议解包
			Nuc_data_unpacked();//解析上位机 NUC 通过 USB-CDC 发来的自瞄数据
			cmd_id_queue_handle();//按注册的频率轮询指令队列，把需要的数据 data_update() 采集后 send_data_to_nuc() 发回NUC（相当于向上位机定时回传状态）。
			cnt_update();		
			can_mailbox_manage();
			vTaskDelay(1);
		}
}

//该函数完全未被调用过 裁判系统串口
void USART6_IRQHandler_1(void)
{
		if(huart6.Instance->SR & UART_FLAG_RXNE)
    {
        __HAL_UART_CLEAR_PEFLAG(&huart6);
    }
    else if(USART6->SR & UART_FLAG_IDLE)
    {
        static uint16_t this_time_rx_len = 0;

        __HAL_UART_CLEAR_PEFLAG(&huart6);

        if((hdma_usart6_rx.Instance->CR & DMA_SxCR_CT) == RESET)
        {
					
            __HAL_DMA_DISABLE(&hdma_usart6_rx);
            this_time_rx_len = REFEREE_USART_RX_BUF_LENGHT - hdma_usart6_rx.Instance->NDTR;
            hdma_usart6_rx.Instance->NDTR = REFEREE_USART_RX_BUF_LENGHT;
            hdma_usart6_rx.Instance->CR |= DMA_SxCR_CT;
            __HAL_DMA_ENABLE(&hdma_usart6_rx);
            fifo_s_puts(&Referee_FIFO, (char*)Referee_Buffer[1], this_time_rx_len);
					
        }
        else
        {
					
            __HAL_DMA_DISABLE(&hdma_usart6_rx);
            this_time_rx_len = REFEREE_USART_RX_BUF_LENGHT - hdma_usart6_rx.Instance->NDTR;
            hdma_usart6_rx.Instance->NDTR = REFEREE_USART_RX_BUF_LENGHT;
            DMA1_Stream1->CR &= ~(DMA_SxCR_CT);
            __HAL_DMA_ENABLE(&hdma_usart6_rx);
            fifo_s_puts(&Referee_FIFO, (char*)Referee_Buffer[1], this_time_rx_len);
        }
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	
    HAL_CAN_GetRxMessage(hcan,CAN_RX_FIFO0,&rx_header,rx_data);
		
		if(hcan->Instance==CAN1){
				switch(rx_header.StdId){
						case 0x142:
							get_keth_measure(&fric_data.dial_motor_data,rx_data);
							break;		
//					case 0x201:
//						get_dji_measure(&fric_data.fric_motor_data[0],rx_data);
//						break;
//					case 0x202:
//						get_dji_measure(&fric_data.fric_motor_data[1],rx_data);
//						break;
//					case 0x011:
//						get_dm_measure(&gimbal_data.pitch_motor_data[0],rx_data);
//						break;										
//					case 0x012:
//							get_dm_measure(&gimbal_data.pitch_motor_data[1],rx_data);
//						break;
					default:
						break;
				}
		}
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	
    HAL_CAN_GetRxMessage(hcan,CAN_RX_FIFO1,&rx_header2,rx_data2);
		
		if(hcan->Instance==CAN2){
			switch(rx_header2.StdId){
//					case 0x141:
//						get_keth_measure(&gimbal_data.yaw_motor_data,rx_data2);
//						break;
//					case 0x142:
//						get_keth_measure(&fric_data.dial_motor_data,rx_data2);
//						break;		
//					case 0x311:
//						chassis_receive_1(&chassis_data.chassis_receive,rx_data2);
//					break;	
//					case 0x312:
//						chassis_receive_2(&chassis_data.chassis_receive,rx_data2);
//						break;										
					default:
						break;
				
				}
		}
}

