#ifndef BSP_CAN_H
#define BSP_CAN_H
#include <stdint.h>

typedef enum { BUS_CAN1, BUS_CAN2 } CanBus;

typedef struct {
    uint16_t id;
    uint8_t len;
    uint8_t data[8];
} CanFrame;

uint32_t board_ms(void);
uint32_t board_can_esr(CanBus bus);
int board_can_start(void);
int board_can_send(CanBus bus, uint16_t id, uint8_t len, const uint8_t *bytes);
int board_can_read(CanBus bus, CanFrame *rx);
#endif
