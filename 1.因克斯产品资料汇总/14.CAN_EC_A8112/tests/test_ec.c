/* Host test. Link ec_a8112.c against two independent simulated CAN ports. */
#include "ec_a8112.h"
#include "bsp_can.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

enum Scenario { NORMAL, DISCONNECTED, DUPLICATE, NO_ACK, REJECT, WRONG_READBACK,
                STALL, LATE_STALL, DROP, FAULT, OVERSPEED, STILL_RUNNING, BAD_FRAME, BAD_FLOAT };
typedef struct {
    enum Scenario mode;
    uint32_t wrote_at, reply_due, last_run, max_gap;
    int rpm;
    uint16_t motor, watchdog;
    unsigned writes, runs, zeros, releases, pending;
    CanFrame reply;
} FakeMotor;
static FakeMotor motors[2][EC_SLOTS];
static unsigned broadcasts;
static uint32_t now;

uint32_t board_ms(void) { return now; }
uint32_t board_can_esr(CanBus bus) { return (uint32_t)bus; }
int board_can_read(CanBus bus, CanFrame *out)
{
    int i;
    for (i = EC_SLOTS - 1; i >= 0; --i) {
        FakeMotor *dev = &motors[bus][i];
        if (!dev->pending || (int32_t)(now - dev->reply_due) < 0) continue;
        *out = dev->reply;
        --dev->pending;
        return 1;
    }
    return 0;
}

static void put16(uint8_t *p, unsigned x)
{
    p[0] = (uint8_t)(x >> 8);
    p[1] = (uint8_t)x;
}

static void put_float(uint8_t *p, float x)
{
    uint32_t u;
    memcpy(&u, &x, 4);
    put16(p, u >> 16);
    put16(p+2, u);
}

int board_can_send(CanBus bus, uint16_t id, uint8_t len, const uint8_t *data)
{
    FakeMotor *dev = NULL;
    unsigned i;
    uint8_t *p;
    uint8_t go[] = {0x43,0,0,0,0,0,10};
    static const uint8_t read_id[] = {255,255,0,0x82};
    static const uint8_t set_id[] = {1,0x23,0,4,4,0x56};

    static const uint8_t stop[] = {0x43,0,0,0,0,0,10};
    if (id == 0x7ff) {
        ++broadcasts;
        dev = &motors[bus][0];
    } else {
        for (i = 0; i < EC_SLOTS; ++i)
            if (motors[bus][i].motor == id) dev = &motors[bus][i];
        if (!dev) {
            assert(len == 2 && data[0] == 0xe0);
            return 1;
        }
    }
    p = dev->reply.data;
    put_float(go+1,(float)dev->rpm);
    /* Odd IDs reply after the next request. Deliver frames out of order. */
    dev->reply_due = now + ((id & 1) ? 4 : 1);
    if (dev->writes) assert(now - dev->wrote_at >= 1200);
    assert(!dev->pending);
    if (dev->mode == DISCONNECTED) return 0;
    memset(&dev->reply, 0, sizeof(dev->reply));
    dev->reply.id = id;
    dev->pending = 1;
    if (id == 0x7ff) {
        if (len == 4) {
            assert(!memcmp(data,read_id,4));
            dev->reply.len = 5;
            p[0] = p[1] = 255;
            p[2] = 1;
            put16(p+3,dev->motor);
            if (dev->mode == DUPLICATE) dev->pending = 2;
            if (dev->mode == BAD_FRAME) dev->reply.len = 4;
        } else {
            assert(len == 6 && !memcmp(data,set_id,6));
            ++dev->writes;
            dev->wrote_at = now;
            dev->reply.len = 4;
            p[2] = 1;
            if (dev->mode == REJECT) put16(p,dev->motor);
            else {
                put16(p,0x456);
                p[3] = 4;
                if (dev->mode != WRONG_READBACK) dev->motor = 0x456;
                if (dev->mode == NO_ACK) dev->pending = 0;
            }
        }
    } else {
        assert(id == dev->motor);
        if (len == 2) {
            assert(data[0] == 0xe0);
            dev->reply.len = 6;
            p[0] = 0xa0;
            p[1] = data[1];
            switch (p[1]) {
            case 1: put_float(p+2,-(float)(bus * 100 + id)); break;
            case 2:
                put_float(p+2,dev->mode == STILL_RUNNING && dev->runs ? 4.0f : 0.0f);
                if (dev->mode == BAD_FLOAT) put16(p+2,0x7fc0);
                break;
            case 3: put_float(p+2,-0.25f); break;
            case 31: dev->reply.len = 4; put16(p+2,dev->watchdog); break;
            default: assert(0);
            }
        } else {
            dev->reply.len = 8;
            p[0] = 0x60;
            p[7] = 104;
            put16(p+5,0xffce);
            if (len == 3) {
                assert(data[0] == 0x63 && !data[1] && !data[2]);
                ++dev->releases;
            } else if (len == 7 && !memcmp(data,stop,7)) {
                ++dev->zeros;
            } else {
                assert(len == 7 && !memcmp(data,go,7));
                assert(!dev->zeros && !dev->releases);
                if (dev->runs && now - dev->last_run > dev->max_gap)
                    dev->max_gap = now - dev->last_run;
                dev->last_run = now;
                ++dev->runs;
                put_float(p+1,(dev->mode == STALL || (dev->mode == LATE_STALL && dev->runs > 45)) ? 0.0f : dev->mode == OVERSPEED ? 15.0f : (float)dev->rpm);
                if (dev->mode == DROP) dev->pending = 0;
                if (dev->mode == FAULT) p[0] |= 4;
            }
        }
    }
    return 1;
}

static void advance(unsigned ms)
{
    uint32_t start = now;
    while (now - start < ms) {
        ec_task();
        ++now;
    }
}

static void setup(void)
{
    unsigned i, bus;
    memset(motors, 0, sizeof(motors));
    broadcasts = 0;
    for (bus = 0; bus < 2; ++bus) {
        for (i = 0; i < EC_SLOTS; ++i) {
            FakeMotor *d = &motors[bus][i];
            d->motor = (uint16_t)(i+1);
            d->watchdog = 500;
            d->rpm = 5;
        }
    }
    now = 0xfffff000U;
    ec_init();
    advance(5100);
    assert(ec.state == EC_BOOT && ec2.state == EC_BOOT);
    advance(900);
    assert(ec.online_count == 8 && ec2.online_count == 8 && !broadcasts);
    for (bus = 0; bus < 2; ++bus)
        for (i = 0; i < EC_SLOTS; ++i) {
            const volatile EcMotor *m = ec_get((CanBus)bus, (uint16_t)(i+1));
            assert(m && m->ready && m->position_deg == -(float)(bus * 100 + i + 1));
            assert(!motors[bus][i].runs && !motors[bus][i].writes);
        }
}

static void isolate(enum Scenario mode)
{
    unsigned i;
    setup();
    for (i=1; i<EC_SLOTS; ++i) motors[0][i].mode = DISCONNECTED;
    motors[0][0].motor = 0x123;
    motors[0][0].mode = mode;
    advance(300);
    ec.single = 1;
    ec.cmd = 1;
    advance(100);
    assert(ec.state == EC_SERVICE && broadcasts == 1);
}

static void write_test(enum Scenario mode, EcResult result, int ack)
{
    isolate(mode);
    assert(ec.found_id == 0x123);
    ec.new_id = 0x456;
    ec.cmd = 2;
    advance(200);
    assert(ec.state == EC_WRITE_WAIT && motors[0][0].writes == 1);
    assert(ec_jog(BUS_CAN2, 4, 5) == EC_BUSY);
    advance(1900);
    assert(ec.found_id == motors[0][0].motor && ec.result == result && ec.write_ack == ack);
    assert(motors[0][0].writes == 1 && broadcasts == 3 && ec2.motor[3].result == EC_PASS);
    ec.single = 0;
    advance(50);
    ec.slot = 7;
    ec.id = ec.found_id;
    ec.cmd = 6;
    advance(450);
    assert(ec.result == EC_BOUND && ec.motor[7].ready && ec.motor[7].id == ec.id);
}

static void jog_test(enum Scenario mode, EcResult result)
{
    FakeMotor *d = &motors[0][2];
    volatile EcMotor *m = &ec.motor[2];
    setup();
    d->mode = mode;
    ec.id = 3;
    ec.cmd = 3;
    advance(130);
    assert(m->result == EC_BUSY);
    advance(1800);
    assert(ec.result == result);
    assert(m->state == EC_MONITOR && m->result == result && d->runs && d->zeros && d->releases);
    assert(m->stop_confirmed == (mode != STILL_RUNNING));
    if (mode == NORMAL) assert(m->peak_rpm == 5 && m->good_samples >= 70 && m->temperature_c == 27);
    if (mode == FAULT) assert(m->test_error == 4);
    if (mode == FAULT || mode == DROP || mode == OVERSPEED) assert(d->runs == 1);
    assert(!motors[0][1].runs && !motors[1][2].runs && !broadcasts);
}

static void stress(void)
{
    unsigned bus, i;
    setup();
    for (bus = 0; bus < 2; ++bus)
        for (i=0; i<8; ++i) {
            int rpm = (int)(i%5+1) * ((i+bus)%2 ? 1 : -1);
            motors[bus][i].rpm = rpm;
            assert(ec_jog((CanBus)bus, (uint16_t)(i+1), rpm) == EC_BUSY);
        }
    advance(1900);
    for (bus = 0; bus < 2; ++bus)
        for (i=0; i<8; ++i) {
            const volatile EcMotor *m = ec_get((CanBus)bus, (uint16_t)(i+1));
            assert(m->result == EC_PASS && m->stop_confirmed);
            assert(m->peak_rpm == motors[bus][i].rpm && m->good_samples >= 70);
            assert(motors[bus][i].max_gap <= 12);
        }
    assert(!broadcasts);
}

int main(void)
{
    setup();
    ec.cmd = 1;
    ec2.cmd = 2;
    advance(5);
    assert(!broadcasts && ec.result == EC_SINGLE_ONLY && ec2.result == EC_SINGLE_ONLY);
    ec.single = 1;
    ec.cmd = 1;
    advance(5);
    assert(!broadcasts && !ec.single && ec.result == EC_CONFLICT);
    assert(ec_bind(BUS_CAN1, 2, 4) == EC_CONFLICT);
    assert(ec_bind(BUS_CAN1, 2, 0x7ff) == EC_BAD_ID);
    assert(ec_bind(BUS_CAN1, 8, 1) == EC_BAD_ID);
    assert(ec_jog(BUS_CAN1, 0, 1) == EC_BAD_ID);
    assert(ec_jog(BUS_CAN1, 1, -6) == EC_BAD_RPM);
    assert(ec_jog(BUS_CAN2, 1, 0) == EC_BAD_RPM);
    assert(!ec_get((CanBus)3,1));
    motors[0][0].watchdog = 0;
    assert(ec_jog(BUS_CAN1,1,5) == EC_BUSY);
    advance(50);
    assert(ec.motor[0].result == EC_WATCHDOG && !motors[0][0].runs);
    motors[0][1].mode = BAD_FLOAT;
    motors[1][1].mode = DISCONNECTED;
    advance(400);
    assert(!ec.motor[1].ready && !ec2.motor[1].online);
    assert(ec.online_count == 7 && ec2.online_count == 7);

    setup();
    motors[0][1].mode = DROP;
    motors[0][2].rpm = -3;
    ec.id = 3;
    ec.test_rpm = -3;
    ec.cmd = 3;
    ec2.id = 3;
    ec2.cmd = 3;
    assert(ec_jog(BUS_CAN1, 2, 5) == EC_BUSY);
    assert(ec_jog(BUS_CAN1, 7, 5) == EC_BUSY);
    advance(150);
    assert(ec.motor[2].rpm == -3 && ec2.motor[2].rpm == 5);
    assert(ec_bind(BUS_CAN1, 2, 12) == EC_NOT_READY);
    ec.id = 7;
    ec.cmd = 4;
    advance(1800);
    assert(ec.motor[1].result == EC_LINK_LOST && motors[0][1].runs == 1);
    assert(ec.motor[6].result == EC_CANCELLED && ec.motor[6].stop_confirmed);
    assert(ec.motor[2].result == EC_PASS && ec2.motor[2].result == EC_PASS);
    assert(!motors[0][0].runs && !motors[1][6].runs && !broadcasts);

    setup();
    ec.cmd = ec2.cmd = 3;
    advance(100);
    ec.cmd = 5;
    advance(100);
    assert(ec.motor[0].state == EC_STOPPING && ec2.motor[0].state == EC_RUNNING);
    ec_stop_request = 1;
    advance(1050);
    assert(ec.motor[0].result == EC_CANCELLED && ec2.motor[0].result == EC_CANCELLED);

    /* Sparse tables: peer IDs do not acknowledge these parameter requests. */
    setup();
    motors[0][3].motor = 2046;
    assert(ec_bind(BUS_CAN1, 3, 2046) == EC_BOUND);
    assert(ec_bind(BUS_CAN1, 6, 0) == EC_BOUND);
    advance(500);
    assert(!ec_get(BUS_CAN1, 4) && !ec_get(BUS_CAN1, 7));
    assert(ec_get(BUS_CAN1, 2046)->ready);
    ec.id = 2046;
    ec.cmd = 3;
    advance(1900);
    assert(ec.result == EC_PASS && motors[0][3].runs && !motors[1][3].runs);

    /* Cancel before the watchdog and speed checks can finish. */
    setup();
    ec.cmd = 3;
    advance(1);
    ec.cmd = 4;
    advance(500);
    assert(!motors[0][0].runs && ec.motor[0].result == EC_CANCELLED);
    stress();
    jog_test(NORMAL,EC_PASS);
    jog_test(STALL,EC_NO_MOTION);
    jog_test(LATE_STALL,EC_NO_MOTION);
    jog_test(DROP,EC_LINK_LOST);
    jog_test(FAULT,EC_FAULT);
    jog_test(OVERSPEED,EC_ABNORMAL);
    jog_test(STILL_RUNNING,EC_STOP_UNCONFIRMED);
    isolate(DUPLICATE);
    assert(ec.result == EC_CONFLICT && !ec.found_id);
    isolate(BAD_FRAME);
    assert(ec.result == EC_NO_ID && !ec.found_id);
    write_test(NORMAL,EC_WRITE_OK,1);
    write_test(NO_ACK,EC_WRITE_OK,0);
    write_test(REJECT,EC_WRITE_FAILED,2);
    write_test(WRONG_READBACK,EC_WRITE_FAILED,1);
    puts("PASS: 2x8 nodes, reordered replies, independent jogs, stops, faults and isolated ID service");
    return 0;
}
