#include "bsp_can.h"
#include "can.h"
#include <string.h>

uint32_t board_ms(void) { return HAL_GetTick(); }
static CAN_HandleTypeDef *handle(CanBus bus)
{
    return bus == BUS_CAN1 ? &hcan1 : &hcan2;
}

uint32_t board_can_esr(CanBus bus) { return handle(bus)->Instance->ESR; }

int board_can_start(void)
{
    CAN_FilterTypeDef filter = {0};
    filter.SlaveStartFilterBank = 14;
    filter.FilterBank = 0;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterMaskIdLow = CAN_RI0R_IDE | CAN_RI0R_RTR;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation = ENABLE;
    /* Poll FIFO0 in main. No CAN interrupt competes for a response. */
    /* Both controllers share the filter banks. Set the split before starting. */
    if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK) return 0;
    filter.FilterBank = filter.SlaveStartFilterBank;
    return HAL_CAN_ConfigFilter(&hcan2, &filter) == HAL_OK &&
           HAL_CAN_Start(&hcan1) == HAL_OK &&
           HAL_CAN_Start(&hcan2) == HAL_OK;
}

int board_can_read(CanBus bus, CanFrame *rx)
{
    CAN_HandleTypeDef *can = handle(bus);
    CAN_RxHeaderTypeDef h;
    if (!HAL_CAN_GetRxFifoFillLevel(can, CAN_RX_FIFO0)) return 0;
    if (HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &h, rx->data) != HAL_OK ||
        h.IDE != CAN_ID_STD || h.RTR != CAN_RTR_DATA || h.DLC > 8) return 0;
    rx->id = (uint16_t)h.StdId;
    rx->len = (uint8_t)h.DLC;
    return 1;
}

int board_can_send(CanBus bus, uint16_t id, uint8_t len, const uint8_t *bytes)
{
    CAN_HandleTypeDef *can = handle(bus);
    CAN_TxHeaderTypeDef h = {0};
    uint8_t buf[8] = {0};
    uint32_t mailbox, shift, start, status;
    if (len > 8 || !HAL_CAN_GetTxMailboxesFreeLevel(can)) return 0;
    h.StdId = id;
    h.IDE = CAN_ID_STD;
    h.RTR = CAN_RTR_DATA;
    h.DLC = len;
    memcpy(buf, bytes, len);
    if (HAL_CAN_AddTxMessage(can, &h, buf, &mailbox) != HAL_OK) return 0;

    /* HAL returns a one-hot mailbox mask. Check real transmission, not enqueue. */
    shift = (mailbox == CAN_TX_MAILBOX0) ? 0U :
            (mailbox == CAN_TX_MAILBOX1) ? 8U : 16U;
    start = board_ms();
    do {
        status = can->Instance->TSR >> shift;
        if (status & CAN_TSR_RQCP0) {
            can->Instance->TSR = CAN_TSR_RQCP0 << shift;
            return (status & CAN_TSR_TXOK0) != 0;
        }
    } while (board_ms() - start < 3U);
    HAL_CAN_AbortTxRequest(can, mailbox);
    return 0;
}
