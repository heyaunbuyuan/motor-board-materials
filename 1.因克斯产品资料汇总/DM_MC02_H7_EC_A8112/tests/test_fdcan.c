/* Host-only HAL doubles. Compile with the actual board headers and bsp_can.c. */
#include "fdcan.h"
#include "bsp_can.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

FDCAN_HandleTypeDef hfdcan1, hfdcan2;
static FDCAN_GlobalTypeDef regs[2];
static FDCAN_RxHeaderTypeDef rx;
static FDCAN_TxHeaderTypeDef tx;
static FDCAN_HandleTypeDef *expected;
static uint8_t data[8];
static unsigned filters, globals, starts, aborts, sends;
static uint32_t tick, pending, room = 1;

uint32_t HAL_GetTick(void) { return tick++; }
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h,
                                         const FDCAN_FilterTypeDef *f)
{
    assert(f->FilterType == FDCAN_FILTER_MASK && f->FilterIndex == 0);
    assert(f->IdType == FDCAN_STANDARD_ID && f->FilterConfig == FDCAN_FILTER_TO_RXFIFO0);
    assert(f->FilterID1 == 0 && f->FilterID2 == 0);
    filters |= h == &hfdcan1 ? 1U : 2U;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h,
                         uint32_t a, uint32_t b, uint32_t c, uint32_t d)
{
    assert(a == FDCAN_REJECT && b == FDCAN_REJECT);
    assert(c == FDCAN_REJECT_REMOTE && d == FDCAN_REJECT_REMOTE);
    globals |= h == &hfdcan1 ? 1U : 2U;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h)
{
    starts |= h == &hfdcan1 ? 1U : 2U;
    return HAL_OK;
}
uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *h, uint32_t fifo)
{
    assert(h == expected && fifo == FDCAN_RX_FIFO0);
    return 1;
}
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t fifo,
                                        FDCAN_RxHeaderTypeDef *hdr, uint8_t *out)
{
    assert(h == expected && fifo == FDCAN_RX_FIFO0);
    *hdr = rx;
    memset(out, 0x5a, rx.DataLength == FDCAN_DLC_BYTES_64 ? 64 : rx.DataLength);
    return HAL_OK;
}
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *h)
{
    assert(h == expected);
    return room;
}
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h,
                        const FDCAN_TxHeaderTypeDef *hdr, const uint8_t *payload)
{
    assert(h == expected);
    ++sends;
    tx = *hdr;
    memcpy(data, payload, 8);
    return HAL_OK;
}
uint32_t HAL_FDCAN_GetLatestTxFifoQRequestBuffer(const FDCAN_HandleTypeDef *h)
{
    assert(h == expected);
    return 4U;
}
uint32_t HAL_FDCAN_IsTxBufferMessagePending(const FDCAN_HandleTypeDef *h, uint32_t mask)
{
    assert(h == expected && mask == 4U);
    return pending;
}
HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *h, uint32_t mask)
{
    assert(h == expected && mask == 4U);
    ++aborts;
    return HAL_OK;
}

int main(void)
{
    const uint8_t payload[] = {0x43,0x40,0xa0,0,0,0,10,0x99};
    CanFrame frame;
    unsigned port, len;
    hfdcan1.Instance = &regs[0];
    hfdcan2.Instance = &regs[1];
    assert(board_can_start() && filters == 3 && globals == 3 && starts == 3);
    assert(FDCAN_DLC_BYTES_8 == 8 && FDCAN_DLC_BYTES_2 == 2);
    for (port = 0; port < 2; ++port) {
        CanBus bus = (CanBus)port;
        expected = port ? &hfdcan2 : &hfdcan1;
        regs[port].TXBTO = 4;
        for (len = 2; len <= 8; ++len) {
            uint16_t id = len == 4 ? 0x7ff : 0x123;
            assert(board_can_send(bus, id, (uint8_t)len, payload));
            assert(tx.Identifier == id && tx.IdType == FDCAN_STANDARD_ID);
            assert(tx.DataLength == len && tx.TxFrameType == FDCAN_DATA_FRAME);
            assert(tx.FDFormat == FDCAN_CLASSIC_CAN && tx.BitRateSwitch == FDCAN_BRS_OFF);
            assert(!memcmp(payload, data, len) && (len == 8 || data[len] == 0));
            memset(&rx, 0, sizeof(rx));
            rx.Identifier = id;
            rx.DataLength = len;
            assert(board_can_read(bus, &frame));
            assert(frame.len == len && frame.id == id && frame.data[len-1] == 0x5a);
        }
        rx.IdType = FDCAN_EXTENDED_ID;
        assert(!board_can_read(bus, &frame));
        rx.IdType = FDCAN_STANDARD_ID;
        rx.RxFrameType = FDCAN_REMOTE_FRAME;
        assert(!board_can_read(bus, &frame));
        rx.RxFrameType = FDCAN_DATA_FRAME;
        rx.FDFormat = FDCAN_FD_CAN;
        assert(!board_can_read(bus, &frame));
        rx.FDFormat = FDCAN_CLASSIC_CAN;
        rx.DataLength = FDCAN_DLC_BYTES_64;
        assert(!board_can_read(bus, &frame));
        assert(!board_can_send(bus, 0x800, 2, payload));
        assert(!board_can_send(bus, 1, 9, payload));
        room = 0;
        assert(!board_can_send(bus, 1, 2, payload));
        room = 1;
        regs[port].TXBTO = 1;
        assert(!board_can_send(bus, 1, 2, payload));
        pending = 1;
        tick = 0xfffffffeU;
        assert(!board_can_send(bus, 1, 2, payload) && aborts == port + 1);
        pending = 0;
        regs[port].PSR = FDCAN_PSR_BO;
        regs[port].CCCR = FDCAN_CCCR_INIT;
        assert(!board_can_send(bus, 1, 2, payload));
        assert(!(regs[port].CCCR & FDCAN_CCCR_INIT));
        assert(board_can_esr(bus) == FDCAN_PSR_BO);
    }
    assert(sends == 18);
    puts("PASS: dual FDCAN routing, classic headers, DLC, filters, TX outcome and timeout");
    return 0;
}
