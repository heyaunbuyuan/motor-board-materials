#ifndef DJI_MOTOR_H
#define DJI_MOTOR_H

#include <stdint.h>

typedef struct{
	uint8_t id;
    uint16_t ecd;
	int16_t speed_rpm; 
	int16_t given_current;
	uint8_t temperate;
	int16_t last_ecd;
	
	int16_t current;
	uint8_t lost_cnt;
}dji_motor_measure_t;

void get_dji_measure(dji_motor_measure_t* data,uint8_t* rx_data);

#endif