/* ENCOS V1.7. Each port has its own ID table, receive dispatcher and scheduler. */
#include "ec_a8112.h"
#include <string.h>

#define CONFIG_ID 0x7ffU
#define ID_DELAY 1200U
#define JOG_MS 800U
#define PERIOD_MS 10U
#define RX_MS 6U

/* One row per bus. A zero disables that slot. */
static const uint16_t default_ids[2][EC_SLOTS] = {
    {1,2,3,4,5,6,7,8}, /* CAN1 */
    {1,2,3,4,5,6,7,8}  /* CAN2 */
};

volatile EcPort ec, ec2;
volatile uint32_t ec_stop_request;

typedef enum { IDLE, POSITION = 1, SPEED = 2, CURRENT = 3, WATCHDOG = 31,
               DRIVE, BRAKE, RELEASE } Request;

typedef struct {
    volatile EcMotor *m;
    uint16_t id; /* Private address, never taken from a live Watch edit during motion. */
    uint32_t phase, sent, last_speed, last_good;
    Request pending;
    uint8_t poll;
    int rpm;
    EcResult outcome;
} Node;

typedef struct {
    CanBus bus;
    volatile EcPort *v;
    Node nodes[EC_SLOTS];
    uint32_t last_tx, phase, last_query;
    unsigned cursor;
    Node *watched; /* Result of the last jog submitted through Watch. */
    uint16_t found, target, candidate;
    uint8_t conflict, queried;
} Port;

static Port ports[2];

static Port *port_for(CanBus bus)
{
    if (bus != BUS_CAN1 && bus != BUS_CAN2) return NULL;
    return ports[bus].v ? &ports[bus] : NULL;
}

static Node *lookup(Port *p, uint32_t id)
{
    unsigned i;
    if (!p || !id || id >= CONFIG_ID) return NULL;
    for (i = 0; i < EC_SLOTS; ++i)
        if (p->nodes[i].id == id) return &p->nodes[i];
    return NULL;
}

const volatile EcMotor *ec_get(CanBus bus, uint16_t id)
{
    Node *n = lookup(port_for(bus), id);
    return n ? n->m : NULL;
}

static float mag(float x) { return x < 0 ? -x : x; }

static uint16_t be16(const uint8_t *b)
{
    return (uint16_t)((b[0] << 8) | b[1]);
}

static int read_float(const uint8_t *b, float *out)
{
    uint32_t u = ((uint32_t)be16(b) << 16) | be16(b+2);
    if ((u & 0x7f800000U) == 0x7f800000U) return 0;
    memcpy(out, &u, 4);
    return 1;
}

static int idle(const Port *p)
{
    unsigned i;
    for (i = 0; i < EC_SLOTS; ++i)
        if (p->nodes[i].id && p->nodes[i].m->state != EC_MONITOR) return 0;
    return 1;
}

static void reset_slot(Port *p, unsigned i, uint16_t id)
{
    Node *n = &p->nodes[i];
    memset(n, 0, sizeof(*n));
    n->m = &p->v->motor[i];
    memset((void *)n->m, 0, sizeof(*n->m));
    n->id = n->m->id = id;
    n->m->state = id ? EC_MONITOR : EC_DISABLED;
    n->sent = board_ms() - 50U;
}

EcResult ec_bind(CanBus bus, unsigned slot, uint16_t id)
{
    Port *p = port_for(bus);
    Node *other;
    if (!p || slot >= EC_SLOTS || id >= CONFIG_ID) return EC_BAD_ID;
    if (p->v->state != EC_MONITOR || !idle(p)) return EC_NOT_READY;
    other = lookup(p, id);
    if (other && other != &p->nodes[slot]) return EC_CONFLICT;
    reset_slot(p, slot, id);
    return EC_BOUND;
}

static int watchdog_ok(const volatile EcMotor *m)
{
    return m->watchdog_ms >= 50 && m->watchdog_ms <= 500;
}

static void finish(Node *n, EcResult result)
{
    n->pending = IDLE;
    n->m->state = EC_MONITOR;
    n->m->result = result;
    n->sent = board_ms();
}

EcResult ec_jog(CanBus bus, uint16_t id, int rpm)
{
    Port *p = port_for(bus);
    Node *n = lookup(p, id);
    volatile EcMotor *m;
    if (!n) return EC_BAD_ID;
    if (!rpm || rpm < -5 || rpm > 5) return EC_BAD_RPM;
    m = n->m;
    if (p->v->state != EC_MONITOR || p->v->single ||
        m->state != EC_MONITOR || !m->ready || board_ms() - n->last_speed > 200U)
        return EC_NOT_READY;
    m->ready = m->test_error = m->stop_confirmed = 0;
    m->peak_rpm = 0;
    m->good_samples = 0;
    n->rpm = rpm;
    m->target_rpm = (int8_t)rpm;
    m->state = EC_CHECK_WATCHDOG;
    m->result = EC_BUSY;
    n->phase = board_ms();
    /* Let an outstanding background query complete before the preflight. */
    return EC_BUSY;
}

static void begin_stop(Node *n, EcResult result)
{
    n->m->state = EC_STOPPING;
    n->m->test_error = n->m->error;
    n->outcome = result;
    n->phase = board_ms();
    /* Let any in-flight drive ACK finish before matching a brake ACK. */
    if (n->pending == IDLE) n->sent = n->phase - PERIOD_MS;
}

EcResult ec_stop(CanBus bus, uint16_t id)
{
    Node *n = lookup(port_for(bus), id);
    if (!n) return EC_BAD_ID;
    if (n->m->state == EC_RUNNING) begin_stop(n, EC_CANCELLED);
    else if (n->m->state == EC_CHECK_WATCHDOG || n->m->state == EC_CHECK_SPEED)
        finish(n, EC_CANCELLED);
    return EC_STOP_REQUESTED;
}

static void stop_bus(Port *p)
{
    unsigned i;
    for (i = 0; i < EC_SLOTS; ++i)
        if (p->nodes[i].id) ec_stop(p->bus, p->nodes[i].id);
}

void ec_stop_all(void)
{
    unsigned i;
    for (i = 0; i < 2; ++i) {
        if (!ports[i].v) continue;
        ports[i].v->cmd = 0;
        stop_bus(&ports[i]);
    }
}

/* Match an outstanding request on this node only. No FIFO flushing. */
static int decode(Node *n, const CanFrame *rx)
{
    volatile EcMotor *m = n->m;
    const uint8_t *b = rx->data;
    Request req = n->pending;
    float value;
    if (req == IDLE) return 0;
    if (req <= WATCHDOG) {
        if (rx->len != (req == WATCHDOG ? 4 : 6) ||
            (b[0] >> 5) != 5 || b[1] != req) return 0;
    } else if (rx->len != 8 || (b[0] >> 5) != 3) return 0;
    ++m->rx_count;
    m->error = b[0] & 31U;
    if (m->error) return -1;
    if (req == WATCHDOG) {
        m->watchdog_ms = be16(b+2);
        return 1;
    }
    if (!read_float(b + (req <= WATCHDOG ? 2 : 1), &value)) return -1;
    if (req == POSITION) m->position_deg = value;
    else if (req == CURRENT) m->current_a = value;
    else {
        m->rpm = value;
        n->last_speed = board_ms();
        m->online = 1;
        if (req >= DRIVE) {
            m->current_a = (int16_t)be16(b+5) * 0.01f;
            m->temperature_c = (b[7] - 50) * 0.5f;
        }
    }
    return 1;
}

static void completed(Node *n, int ok)
{
    volatile EcMotor *m = n->m;
    Request req = n->pending;
    uint32_t now = board_ms();
    n->pending = IDLE;
    if (!ok) {
        m->ready = 0;
        if (req == SPEED || req >= DRIVE) m->online = 0;
        if (req == WATCHDOG) m->watchdog_ms = 0;
    }
    switch (m->state) {
    case EC_CHECK_WATCHDOG:
        if (!ok) finish(n, m->error ? EC_FAULT : EC_LINK_LOST);
        else if (req == WATCHDOG) {
            if (watchdog_ok(m)) m->state = EC_CHECK_SPEED;
            else finish(n, EC_WATCHDOG);
        }
        break;
    case EC_CHECK_SPEED:
        if (!ok || mag(m->rpm) >= 0.5f)
            finish(n, m->error ? EC_FAULT : EC_NOT_READY);
        else {
            m->state = EC_RUNNING;
            n->phase = now;
            n->sent = now - PERIOD_MS;
        }
        break;
    case EC_RUNNING:
        if (!ok) begin_stop(n, m->error ? EC_FAULT : EC_LINK_LOST);
        else if (mag(m->rpm) > 10 || m->rpm * (n->rpm < 0 ? -1 : 1) < -2 ||
                 mag(m->current_a) > 2 || m->temperature_c >= 80)
            begin_stop(n, EC_ABNORMAL);
        else {
            if (mag(m->rpm) > mag(m->peak_rpm)) m->peak_rpm = m->rpm;
            if (mag(m->rpm - n->rpm) <= mag((float)n->rpm) * 0.4f) {
                ++m->good_samples;
                n->last_good = now;
            }
        }
        break;
    case EC_STOPPING:
        if (!ok && m->error) {
            m->test_error = m->error;
            n->outcome = EC_FAULT;
        } else if (!ok && n->outcome == EC_PASS) n->outcome = EC_LINK_LOST;
        break;
    case EC_VERIFY_STOP:
        m->stop_confirmed = ok && mag(m->rpm) < 0.5f;
        if (m->error) {
            m->test_error = m->error;
            n->outcome = EC_FAULT;
        } else if (!m->stop_confirmed &&
                   (n->outcome == EC_PASS || n->outcome == EC_NO_MOTION))
            n->outcome = EC_STOP_UNCONFIRMED;
        finish(n, n->outcome);
        break;
    default: break;
    }
}

static void transmit(Port *p, Node *n, Request req)
{
    uint8_t b[7] = {0xe0,0,0,0,0,0,10};
    uint8_t len = 2;
    uint32_t u;
    float rpm;
    if (req == DRIVE || req == BRAKE) {
        rpm = req == DRIVE ? (float)n->rpm : 0.0f;
        memcpy(&u, &rpm, 4);
        b[0] = 0x43;
        b[1] = (uint8_t)(u >> 24);
        b[2] = (uint8_t)(u >> 16);
        b[3] = (uint8_t)(u >> 8);
        b[4] = (uint8_t)u;
        len = 7;
    } else if (req == RELEASE) {
        b[0] = 0x63;
        len = 3;
    } else b[1] = (uint8_t)req;

    p->last_tx = n->sent = board_ms();
    n->pending = req;
    if (!board_can_send(p->bus, n->id, len, b)) {
        ++n->m->tx_failed;
        completed(n, 0);
    }
}

static void update_node(Node *n, uint32_t now)
{
    volatile EcMotor *m = n->m;
    if (n->pending != IDLE && now - n->sent >= RX_MS) {
        m->ready = 0;
        ++m->timeouts;
        completed(n, 0);
        return;
    }
    if (now - n->last_speed > 200U) m->online = 0;
    if (m->state == EC_MONITOR)
        m->ready = m->online && !m->error && mag(m->rpm) < 0.5f && watchdog_ok(m);
    else if (m->state == EC_RUNNING) {
        if (now - n->sent > 30U) begin_stop(n, EC_LINK_LOST);
        else if (now - n->phase >= JOG_MS && n->pending == IDLE)
            begin_stop(n, m->good_samples >= 30 && now - n->last_good <= 100U ?
                       EC_PASS : EC_NO_MOTION);
    } else if (m->state == EC_STOPPING && now - n->phase >= 850U)
        m->state = EC_VERIFY_STOP;
    else if ((m->state == EC_CHECK_SPEED || m->state == EC_CHECK_WATCHDOG) &&
             now - n->phase >= 100U) finish(n, EC_NOT_READY);
}

/* At most one TX per tick per bus. Serve due controls first, then preflight
 * and background reads. Each node can have one response outstanding. */
static void schedule(Port *p)
{
    static const Request polls[] = {SPEED, POSITION, SPEED, CURRENT, SPEED, WATCHDOG};
    uint32_t now = board_ms();
    unsigned i, pass;
    if (now == p->last_tx) return;
    for (pass = 0; pass < 3; ++pass) {
        for (i = 0; i < EC_SLOTS; ++i) {
            unsigned slot = (p->cursor + i) % EC_SLOTS;
            Node *n = &p->nodes[slot];
            EcState state = n->m->state;
            Request req = IDLE;
            uint32_t age = now - n->sent;
            if (!n->id || n->pending != IDLE) continue;
            if (pass == 0 && age >= PERIOD_MS) {
                if (state == EC_RUNNING) req = DRIVE;
                if (state == EC_STOPPING) {
                    if (now - n->phase < 150U) req = BRAKE;
                    else if (now - n->phase < 250U) req = RELEASE;
                }
            } else if (pass == 1) {
                if (state == EC_CHECK_WATCHDOG) req = WATCHDOG;
                if (state == EC_CHECK_SPEED || state == EC_VERIFY_STOP) req = SPEED;
            } else if (pass == 2 && state == EC_MONITOR && age >= 50U) {
                req = polls[n->poll];
                n->poll = (uint8_t)((n->poll + 1U) % (sizeof(polls)/sizeof(polls[0])));
            }
            if (req == IDLE) continue;
            p->cursor = (slot + 1U) % EC_SLOTS;
            transmit(p, n, req);
            return;
        }
    }
}

/* Configuration is opt-in on an isolated port. Never broadcast during normal
 * multi-motor polling. These transactions pause only this port. */
static void discover(Port *p)
{
    static const uint8_t request[] = {0xff,0xff,0,0x82};
    p->candidate = p->conflict = 0;
    p->found = p->v->found_id = 0;
    p->queried = 1;
    p->v->state = EC_SEARCH;
    p->v->result = EC_BUSY;
    p->last_query = p->phase = board_ms();
    board_can_send(p->bus, CONFIG_ID, 4, request);
}

static void write_id(Port *p)
{
    uint8_t b[6];
    b[0] = (uint8_t)(p->found >> 8);
    b[1] = (uint8_t)p->found;
    b[2] = 0;
    b[3] = 4;
    b[4] = (uint8_t)(p->target >> 8);
    b[5] = (uint8_t)p->target;
    p->v->write_ack = 0;
    p->v->state = EC_WRITE_WAIT;
    board_can_send(p->bus, CONFIG_ID, 6, b);
    p->phase = board_ms();
}

static void service_rx(Port *p, const CanFrame *rx)
{
    const uint8_t *b = rx->data;
    volatile EcPort *v = p->v;
    float speed;
    if (v->state == EC_CHECK_WRITE && board_ms() - p->phase < RX_MS &&
        rx->id == p->found &&
        rx->len == 6 && b[0] == 0xa0 && b[1] == 2 &&
        read_float(b+2, &speed) && mag(speed) < 0.5f && v->single == 1) {
        write_id(p);
    } else if (rx->id == CONFIG_ID && rx->len >= 4 && b[2] == 1) {
        if (v->state == EC_SEARCH) {
            if (rx->len == 5 && be16(b) == 0xffff) {
                if (p->candidate) p->conflict = 1;
                p->candidate = be16(b+3);
                if (!p->candidate || p->candidate >= CONFIG_ID) p->conflict = 1;
            } else if (be16(b) == 0x8080) p->conflict = 1;
        } else if (v->state == EC_WRITE_WAIT && rx->len == 4) {
            if (be16(b) == p->target && b[3] == 4) v->write_ack = 1;
            if (be16(b) == p->found && b[3] == 0) v->write_ack = 2;
        }
    }
}

static void service_task(Port *p, uint32_t cmd)
{
    static const uint8_t query_speed[] = {0xe0,2};
    volatile EcPort *v = p->v;
    uint32_t now = board_ms();
    unsigned i;
    if (v->state == EC_WRITE_WAIT) {
        if (now - p->phase >= ID_DELAY) discover(p);
    } else if (v->state == EC_SEARCH) {
        if (now - p->phase < 80U) return;
        v->state = EC_SERVICE;
        if (p->conflict) v->result = EC_CONFLICT;
        else {
            p->found = v->found_id = p->candidate;
            if (p->target)
                v->result = p->target == p->found && v->write_ack != 2 ?
                            EC_WRITE_OK : EC_WRITE_FAILED;
            else v->result = p->found ? EC_ID_OK : EC_NO_ID;
        }
        p->target = 0;
    } else if (v->state == EC_CHECK_WRITE) {
        if (now - p->phase >= RX_MS) {
            v->state = EC_SERVICE;
            p->target = 0;
            v->result = EC_NOT_READY;
        }
    } else if (v->single != 1) {
        for (i = 0; i < EC_SLOTS; ++i) reset_slot(p, i, p->nodes[i].id);
        v->state = EC_MONITOR;
        p->found = 0;
    } else if (cmd == 1) {
        if (p->queried && now - p->last_query < ID_DELAY) v->result = EC_NOT_READY;
        else discover(p);
    } else if (cmd == 2) {
        uint32_t target = v->new_id;
        if (!p->found || !target || target >= CONFIG_ID || target == p->found)
            v->result = EC_BAD_ID;
        else {
            p->target = (uint16_t)target;
            v->state = EC_CHECK_WRITE;
            v->result = EC_BUSY;
            p->phase = now;
            board_can_send(p->bus, p->found, 2, query_speed);
        }
    } else if (cmd) v->result = EC_INVALID_COMMAND;
}

static void port_command(Port *p, uint32_t cmd)
{
    volatile EcPort *v = p->v;
    uint32_t id = v->id;
    p->watched = NULL;
    if (cmd == 5) {
        stop_bus(p);
        v->result = EC_STOP_REQUESTED;
    } else if (cmd == 1 || cmd == 2) v->result = EC_SINGLE_ONLY;
    else if (id >= CONFIG_ID) v->result = EC_BAD_ID;
    else if (cmd == 3) {
        v->result = ec_jog(p->bus, (uint16_t)id, v->test_rpm);
        if (v->result == EC_BUSY) p->watched = lookup(p, id);
    }
    else if (cmd == 4) v->result = ec_stop(p->bus, (uint16_t)id);
    else if (cmd == 6) v->result = ec_bind(p->bus, v->slot, (uint16_t)id);
    else v->result = EC_INVALID_COMMAND;
}

static void port_task(Port *p)
{
    volatile EcPort *v = p->v;
    CanFrame rx;
    uint32_t cmd = v->cmd;
    unsigned i, online = 0;
    if (cmd) v->cmd = 0;
    v->can_esr = board_can_esr(p->bus);
    if (v->state == EC_BOOT) {
        if (board_ms() - p->phase < 5200U) return;
        v->state = EC_MONITOR;
    }
    for (i = 0; i < 6 && board_can_read(p->bus, &rx); ++i) {
        if (v->state == EC_MONITOR) {
            Node *n = lookup(p, rx.id);
            if (n && n->pending != IDLE && board_ms() - n->sent < RX_MS) {
                int ok = decode(n, &rx);
                if (ok) completed(n, ok > 0);
            }
        } else service_rx(p, &rx);
    }
    if (v->state != EC_MONITOR) {
        service_task(p, cmd);
        return;
    }
    for (i = 0; i < EC_SLOTS; ++i) {
        Node *n = &p->nodes[i];
        if (!n->id) continue;
        update_node(n, board_ms());
        if (n->m->online) ++online;
    }
    v->online_count = (uint8_t)online;
    if (p->watched && p->watched->m->result != EC_BUSY) {
        v->result = p->watched->m->result;
        p->watched = NULL;
    }
    if (v->single == 1) {
        if (!idle(p) || online > 1) {
            v->single = 0;
            v->result = EC_CONFLICT;
            if (cmd != 4 && cmd != 5) cmd = 0;
        } else {
            for (i = 0; i < EC_SLOTS; ++i) reset_slot(p, i, p->nodes[i].id);
            p->found = v->found_id = 0;
            v->online_count = 0;
            v->state = EC_SERVICE;
            service_task(p, cmd);
            return;
        }
    }
    if (cmd) port_command(p, cmd);
    schedule(p);
}

static void port_init(CanBus bus, volatile EcPort *v)
{
    Port *p = &ports[bus];
    unsigned i;
    memset(p, 0, sizeof(*p));
    memset((void *)v, 0, sizeof(*v));
    p->bus = bus;
    p->v = v;
    v->id = 1;
    v->test_rpm = 5;
    v->state = EC_BOOT;
    for (i = 0; i < EC_SLOTS; ++i) {
        uint16_t id = default_ids[bus][i];
        if (id >= CONFIG_ID || lookup(p, id)) {
            v->result = EC_CONFLICT;
            id = 0;
        }
        reset_slot(p, i, id);
    }
    p->phase = board_ms();
}

void ec_init(void)
{
    ec_stop_request = 0;
    port_init(BUS_CAN1, &ec);
    port_init(BUS_CAN2, &ec2);
}

void ec_task(void)
{
    if (ec_stop_request) {
        ec_stop_request = 0;
        ec_stop_all();
    }
    port_task(&ports[BUS_CAN1]);
    port_task(&ports[BUS_CAN2]);
}
