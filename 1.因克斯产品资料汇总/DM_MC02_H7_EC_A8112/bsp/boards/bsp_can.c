/* DM-MC02 / STM32H723. Classic CAN only, polling, one TX owner. */
#include "bsp_can.h"
#include "fdcan.h"
#include <string.h>

static FDCAN_HandleTypeDef *handle(CanBus bus)
{
    return bus == BUS_CAN1 ? &hfdcan1 : &hfdcan2;
}

uint32_t board_ms(void) { return HAL_GetTick(); }

/* Keep the C-board Watch layout. On H7 can_esr holds the FDCAN PSR. */
uint32_t board_can_esr(CanBus bus) { return handle(bus)->Instance->PSR; }

static int start_port(FDCAN_HandleTypeDef *h)
{
    FDCAN_FilterTypeDef filter = {0};
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterIndex = 0;
    filter.FilterType = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = 0;
    filter.FilterID2 = 0; /* Includes 0x7ff for isolated ID service. */
    return HAL_FDCAN_ConfigFilter(h, &filter) == HAL_OK &&
           HAL_FDCAN_ConfigGlobalFilter(h, FDCAN_REJECT, FDCAN_REJECT,
                       FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK &&
           HAL_FDCAN_Start(h) == HAL_OK;
}

int board_can_start(void)
{
    return start_port(&hfdcan1) && start_port(&hfdcan2);
}

int board_can_read(CanBus bus, CanFrame *rx)
{
    FDCAN_HandleTypeDef *h = handle(bus);
    FDCAN_RxHeaderTypeDef hdr;
    /* HAL copies based on DLC before we can inspect the header. */
    uint8_t raw[64];
    if (!HAL_FDCAN_GetRxFifoFillLevel(h, FDCAN_RX_FIFO0)) return 0;
    if (HAL_FDCAN_GetRxMessage(h, FDCAN_RX_FIFO0, &hdr, raw) != HAL_OK ||
        hdr.IdType != FDCAN_STANDARD_ID || hdr.RxFrameType != FDCAN_DATA_FRAME ||
        hdr.FDFormat != FDCAN_CLASSIC_CAN || hdr.Identifier > 0x7ffU ||
        hdr.DataLength > 8U) return 0;
    rx->id = (uint16_t)hdr.Identifier;
    rx->len = (uint8_t)hdr.DataLength;
    memcpy(rx->data, raw, rx->len);
    return 1;
}

int board_can_send(CanBus bus, uint16_t id, uint8_t len, const uint8_t *bytes)
{
    FDCAN_HandleTypeDef *h = handle(bus);
    FDCAN_TxHeaderTypeDef hdr = {0};
    uint8_t data[8] = {0};
    uint32_t mask, start;
    if (!bytes || id > 0x7ffU || len > 8U) return 0;
    if (h->Instance->PSR & FDCAN_PSR_BO) {
        /* Request bus-off recovery. Do not queue/replay the failed command. */
        CLEAR_BIT(h->Instance->CCCR, FDCAN_CCCR_INIT);
        return 0;
    }
    if (!HAL_FDCAN_GetTxFifoFreeLevel(h)) return 0;
    hdr.Identifier = id;
    hdr.IdType = FDCAN_STANDARD_ID;
    hdr.TxFrameType = FDCAN_DATA_FRAME;
    hdr.DataLength = len; /* Bundled STM32H7 HAL uses unshifted DLC values. */
    hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    hdr.BitRateSwitch = FDCAN_BRS_OFF;
    hdr.FDFormat = FDCAN_CLASSIC_CAN;
    hdr.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    /* HAL reads complete 32-bit words even for 2, 3, 6 and 7-byte frames. */
    memcpy(data, bytes, len);
    if (HAL_FDCAN_AddMessageToTxFifoQ(h, &hdr, data) != HAL_OK) return 0;
    mask = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(h);
    start = board_ms();
    while (HAL_FDCAN_IsTxBufferMessagePending(h, mask)) {
        if (board_ms() - start >= 3U) {
            HAL_FDCAN_AbortTxRequest(h, mask);
            return 0;
        }
    }
    return (h->Instance->TXBTO & mask) != 0U;
}
