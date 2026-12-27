#include "robot_message.h"
#include "configs.h"

#define PI 3.1416
//small low high
nuc_receive_data_t	nuc_receive_data;
nuc_transmit_data_t 	nuc_transmit_data;
cmd_id_queue_t cmd_id_queue;
    uint8_t len;
uint8_t tx_buff[50]={0};
uint16_t nuc_lose_flag = 0;

/*************************** SEND ********************************/

void data_update(uint8_t cmd_id)
{
    switch(cmd_id){
        case GIMBAL_AND_CONFIG_SEND_ID:
				/*8.1*/
						 //nuc_control.action.robot_aim = 2;        
             if(chassis_data.chassis_receive.robot_id==103 )
					 		nuc_transmit_data.robot_gimbal_data_send.mode	=		0;// ï¿½ï¿½ï¿½ï¿½ï¿?
					 	else if(chassis_data.chassis_receive.robot_id== 3 )  
							nuc_transmit_data.robot_gimbal_data_send.mode	=		1;// ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½
//						else if(Robot_Status.robot_id==103 && nuc_control.action.robot_aim == 2)
//							nuc_transmit_data.robot_gimbal_data_send.mode	=		3;// Ð¡ï¿½ï¿½ï¿½ï¿½
//						else if(Robot_Status.robot_id == 3 && nuc_control.action.robot_aim == 2)  
//							nuc_transmit_data.robot_gimbal_data_send.mode	=		2;// Ð¡ï¿½ï¿½ï¿½ï¿½
                        
						
                        
							nuc_transmit_data.robot_gimbal_data_send.pitch      =	    gimbal_data.imu_datas.pitch;
							nuc_transmit_data.robot_gimbal_data_send.pitch_vel  =	    INS_angle_speed_deg[1];
							nuc_transmit_data.robot_gimbal_data_send.yaw	    =		gimbal_data.imu_datas.yaw;
							nuc_transmit_data.robot_gimbal_data_send.yaw_vel    =       INS_angle_speed_deg[2];

						  nuc_transmit_data.robot_gimbal_data_send.roll      =	    gimbal_data.imu_datas.roll;
							nuc_transmit_data.robot_gimbal_data_send.bullet_speed=     22;
							nuc_transmit_data.robot_gimbal_data_send.bullet_count=      Shoot_Data.shooter_number;
            break;
        default:
            break;
    }
}


//void data_update(uint8_t cmd_id)
//{
//    switch(cmd_id)
//		{
//        case GIMBAL_AND_CONFIG_SEND_ID:
//            /*  Update the value of variables here START*/
//						nuc_transmit_data.robot_gimbal_data_send.roll = INS_angle_deg[1];
//            nuc_transmit_data.robot_gimbal_data_send.pitch =	INS_angle_deg[2];
//            nuc_transmit_data.robot_gimbal_data_send.yaw = INS_angle_deg[0];
//				
//				
//						if(Robot_Status.robot_id<100)//ï¿½ì·½ï¿½ï¿½
//						{
//							switch(Autoaim_Mode)//0ï¿½ï¿½ï¿½ï¿½Í¨ï¿½ï¿½ï¿½é£¬1ï¿½ï¿½Ð¡ï¿½ï¿½ï¿½ï¿½2ï¿½ï¿½ï¿½ï¿½ï¿?
//							{
//								case 0:
//									nuc_transmit_data.robot_gimbal_data_send.mode	=1;
//									break;
//								case 1:
//									nuc_transmit_data.robot_gimbal_data_send.mode	=2;
//									break;
//								case 2:
//									nuc_transmit_data.robot_gimbal_data_send.mode	=4;
//									break;
//								default:
//									break;
//							}
//						}
//						else //ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½
//						{
//							switch(Autoaim_Mode)
//							{
//								case 0:
//									nuc_transmit_data.robot_gimbal_data_send.mode	=0;
//									break;
//								case 1:
//									nuc_transmit_data.robot_gimbal_data_send.mode	=3;
//									break;
//								case 2:
//									nuc_transmit_data.robot_gimbal_data_send.mode	=5;
//									break;
//								default:
//									break;
//							}
//						}
//				//r normal 0
//				//b normal 1
//				//r xfu 2
//				//b xfu  3
//				//r dfu 4
//				//b dfu 5
//            /*  Update the value of variables here END*/
//            break;
//        default:
//            break;
//    }
//}

//AA 0C 00 13 00 01 02 03 04 05 06 07 08 09 0A XX

/*************************** SEND ********************************/

void send_data_to_nuc(uint8_t cmd_id)
{
//    uint8_t t[10][4];
//		usb_cdc_data.usb_cdc_send_buf[0]=0xAA;
	
    switch (cmd_id)
		{
				case GIMBAL_AND_CONFIG_SEND_ID:		
						len = 17;
                        usb_cdc_data.usb_cdc_send_buf[0] = 0xff;	
                        usb_cdc_data.usb_cdc_send_buf[1] = len;
                        usb_cdc_data.usb_cdc_send_buf[2] = GIMBAL_AND_CONFIG_SEND_ID;
                        memcpy(usb_cdc_data.usb_cdc_send_buf + 3,	(uint8_t*)&nuc_transmit_data.robot_gimbal_data_send.mode,	sizeof(uint8_t));
                        memcpy(usb_cdc_data.usb_cdc_send_buf + 4,	(uint8_t*)&nuc_transmit_data.robot_gimbal_data_send.roll,	sizeof(float));
                        memcpy(usb_cdc_data.usb_cdc_send_buf + 8,	(uint8_t*)&nuc_transmit_data.robot_gimbal_data_send.pitch,	sizeof(float));
                        memcpy(usb_cdc_data.usb_cdc_send_buf + 12,	(uint8_t*)&nuc_transmit_data.robot_gimbal_data_send.yaw,	sizeof(float));
                        usb_cdc_data.usb_cdc_send_buf[16] = 0x0D;
                        break;

//				case IMU_SEND_ID://0x11
//            len = 28;
//            usb_cdc_data.usb_cdc_send_buf[0] = 0xff;
//            usb_cdc_data.usb_cdc_send_buf[1] = len;
//            usb_cdc_data.usb_cdc_send_buf[2] = IMU_SEND_ID;
//            memcpy(usb_cdc_data.usb_cdc_send_buf + 3,    (uint8_t*)&chassis_imu_data.ax,    sizeof(float));
//            memcpy(usb_cdc_data.usb_cdc_send_buf + 7,    (uint8_t*)&chassis_imu_data.ay,    sizeof(float));
//            memcpy(usb_cdc_data.usb_cdc_send_buf + 11,    (uint8_t*)&chassis_imu_data.az,    sizeof(float));
//            memcpy(usb_cdc_data.usb_cdc_send_buf + 15,    (uint8_t*)&chassis_imu_data.x_gyro,    sizeof(float));
//            memcpy(usb_cdc_data.usb_cdc_send_buf + 19,    (uint8_t*)&chassis_imu_data.y_gyro,    sizeof(float));
//            memcpy(usb_cdc_data.usb_cdc_send_buf + 23,    (uint8_t*)&chassis_imu_data.z_gyro,    sizeof(float));
//            usb_cdc_data.usb_cdc_send_buf[27] = 0x0D;
//            break;
//        
//        case ENEMY_STATE_SEND_ID://0x15
//            len = 46;
//            usb_cdc_data.usb_cdc_send_buf[0] = 0xff;
//            usb_cdc_data.usb_cdc_send_buf[1] = len;
//            usb_cdc_data.usb_cdc_send_buf[2] = ENEMY_STATE_SEND_ID;
//						for(uint8_t i=0;i<6;i++)
//						{
//							memcpy(usb_cdc_data.usb_cdc_send_buf+i*7+3 , (uint8_t*)&enemy_state_data[i].id,                sizeof(uint8_t));
//							memcpy(usb_cdc_data.usb_cdc_send_buf+i*7+4 , (uint8_t*)&enemy_state_data[i].x,                sizeof(uint16_t));
//							memcpy(usb_cdc_data.usb_cdc_send_buf+i*7+6 , (uint8_t*)&enemy_state_data[i].y,                sizeof(uint16_t));
//							memcpy(usb_cdc_data.usb_cdc_send_buf+i*7+8 , (uint8_t*)&enemy_state_data[i].hp,                sizeof(uint16_t));
//						}
//            usb_cdc_data.usb_cdc_send_buf[45] = 0x0D;
//            break;
//            
//        case SELF_DATA_SEND_ID://0x16
//            len = 16;
//            usb_cdc_data.usb_cdc_send_buf[0] = 0xff;
//            usb_cdc_data.usb_cdc_send_buf[1] = len;
//            usb_cdc_data.usb_cdc_send_buf[2] = SELF_DATA_SEND_ID;
//            memcpy(usb_cdc_data.usb_cdc_send_buf + 3,    (uint8_t*)&radar_own_data.x,        sizeof(float));
//            memcpy(usb_cdc_data.usb_cdc_send_buf + 7,    (uint8_t*)&radar_own_data.y,        sizeof(float));
//            memcpy(usb_cdc_data.usb_cdc_send_buf + 11,    (uint8_t*)&radar_own_data.angle,    sizeof(float));
//            usb_cdc_data.usb_cdc_send_buf[15] = 0x0D;
//            break;
//        
//        case MOUSE_SEND_ID://0x17
//            len = 9;
//            usb_cdc_data.usb_cdc_send_buf[0] = 0xff;
//            usb_cdc_data.usb_cdc_send_buf[1] = len;
//            usb_cdc_data.usb_cdc_send_buf[2] = MOUSE_SEND_ID;
//            memcpy(usb_cdc_data.usb_cdc_send_buf + 3,    (uint8_t*)&rc_ctrl.mouse.x,                sizeof(uint16_t));
//            memcpy(usb_cdc_data.usb_cdc_send_buf + 5,    (uint8_t*)&rc_ctrl.mouse.y,                sizeof(uint16_t));
//            memcpy(usb_cdc_data.usb_cdc_send_buf + 7,    (uint8_t*)&rc_ctrl.mouse.press_r,    sizeof(uint8_t));
//            usb_cdc_data.usb_cdc_send_buf[8] = 0x0D;
            break;
						
		//ï¿½Ð·ï¿½ï¿½ï¿½HP
		//case ROBOT_HP_ID:  //0x16
		//if(){}else(){}\
		//(uint8_t){hero engineer 3 4 sentinal outpost}/5 uint16_t base 

		//IMU ï¿½ï¿½ï¿½Ù¶ï¿½
		//case IMU_MOUSE_SEND_ID:   //0x17
		//ï¿½È¼ï¿½ï¿½Ù¶ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½    (uint_8)ax,ay,az
		//ï¿½ï¿½ï¿½ï¿½Ù¶ï¿?	(uint8_t){x,y,z}/10,press_r

				default:
            break;
		}
    usb_data_send(usb_cdc_data.usb_cdc_send_buf,len);
			
}

/*************************** RECV ********************************/
void Nuc_data_unpacked()
{
	memcpy(&tx_buff,usb_cdc_data.usb_cdc_rx_buf,50);
	if(usb_cdc_data.usb_cdc_rx_flag==1)
	{
		usb_cdc_data.usb_cdc_rx_flag=0;

		if(usb_cdc_data.usb_cdc_rx_buf[0] == 0xff && usb_cdc_data.usb_cdc_rx_buf[30] == 0x0d && usb_cdc_data.usb_cdc_rx_buf[2] == AIM_DATA_RECV_ID)
        {
            nuc_receive_data.aim_data_received.is_fire = usb_cdc_data.usb_cdc_rx_buf[3];
            memcpy((uint8_t*)&nuc_receive_data.aim_data_received.pitch,&usb_cdc_data.usb_cdc_rx_buf[4],sizeof(float));
            memcpy((uint8_t*)&nuc_receive_data.aim_data_received.yaw,&usb_cdc_data.usb_cdc_rx_buf[8],sizeof(float));
            memcpy((uint8_t*)&nuc_receive_data.aim_data_received.distance,&usb_cdc_data.usb_cdc_rx_buf[12],sizeof(float));
            memcpy((uint8_t*)&nuc_receive_data.aim_data_received.top_freq,&usb_cdc_data.usb_cdc_rx_buf[16],sizeof(float));
            memcpy((uint8_t*)&nuc_receive_data.aim_data_received.top_ampl,&usb_cdc_data.usb_cdc_rx_buf[20],sizeof(float));
            memcpy((uint8_t*)&nuc_receive_data.aim_data_received.jump_time,&usb_cdc_data.usb_cdc_rx_buf[24],sizeof(float));
            nuc_receive_data.aim_data_received.shoot_freq = usb_cdc_data.usb_cdc_rx_buf[28];
            nuc_receive_data.aim_data_received.target_number = usb_cdc_data.usb_cdc_rx_buf[29];
            
            if(nuc_receive_data.aim_data_received.distance>0) 
                nuc_receive_data.aim_data_received.success=1;
            else  
                nuc_receive_data.aim_data_received.success=0;
			if(nuc_receive_data.aim_data_received.jump_time >= 1) 
				nuc_receive_data.aim_data_received.top_ampl = 1;
        }

	}
}

/*************************** SUPPORT ********************************/


void float_to_u8(float* float_in,uint8_t* u8_out)
{
    uint8_t farray[4];
    *(float*)farray=*float_in;
    u8_out[3]=farray[3];
    u8_out[2]=farray[2];
    u8_out[1]=farray[1];
    u8_out[0]=farray[0];
}

void u8_to_float(uint8_t* datain,float* dataout)
{
    *dataout=*(float *)datain;
}

void cmd_id_task_create(uint8_t cmd_id,uint16_t freq)
{
	cmd_id_queue.cmd_id_queue[cmd_id_queue.total_num]=cmd_id;
	cmd_id_queue.cmd_id_frq[cmd_id_queue.total_num]=1000/(freq%1000);
  cmd_id_queue.total_num+=1;
}

void cmd_id_queue_handle()
{
    for(int i=0;i<cmd_id_queue.total_num;i++){
            if(cmd_id_queue.now_pos%cmd_id_queue.cmd_id_frq[i]==0){
                data_update(cmd_id_queue.cmd_id_queue[i]);
                send_data_to_nuc(cmd_id_queue.cmd_id_queue[i]);//µ÷ÊÔusb·¢ËÍvofaÊ±ÔÝÊ±×¢ÊÍµô
            }
    }
    cmd_id_queue.now_pos++;
    if(cmd_id_queue.now_pos>=1000){
        cmd_id_queue.now_pos=0;
    }
}

void cmd_id_init()
{
    cmd_id_queue.total_num=0;
    cmd_id_queue.now_pos=0;
}


uint8_t CRC_Calculation(uint8_t *ptr, uint16_t len) 
{
	uint8_t crc = 0xff;
	while (len--) {
		crc = CRC08_Table[crc ^ *ptr++];
	}
	return crc;
}
