#include "dji_motor.h"

void get_dji_measure(dji_motor_measure_t* data,uint8_t* rx_data)
{
	data->last_ecd=data->ecd;
	data->ecd=(uint16_t)((rx_data[0] << 8) | rx_data[1]);
	data->speed_rpm=(uint16_t)((rx_data[2] << 8) | rx_data[3]);
	data->given_current=(uint16_t)((rx_data[4] << 8) | rx_data[5]);
	data->temperate=rx_data[6];
	data->lost_cnt = 0;

}