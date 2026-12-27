#ifndef EC_A8112_H
#define EC_A8112_H
#include "bsp_can.h"

#define EC_SLOTS 8

typedef enum {
    EC_BOOT, EC_MONITOR, EC_CHECK_WATCHDOG, EC_CHECK_SPEED,
    EC_RUNNING, EC_STOPPING, EC_VERIFY_STOP, EC_SERVICE, EC_SEARCH,
    EC_CHECK_WRITE, EC_WRITE_WAIT, EC_INIT_ERROR, EC_DISABLED
} EcState;

typedef enum {
    EC_NONE, EC_BUSY, EC_ID_OK, EC_WRITE_OK, EC_PASS, EC_CANCELLED,
    EC_NO_ID, EC_BAD_ID, EC_NOT_READY, EC_WRITE_FAILED, EC_CONFLICT,
    EC_WATCHDOG, EC_FAULT, EC_LINK_LOST, EC_ABNORMAL, EC_NO_MOTION,
    EC_STOP_UNCONFIRMED, EC_INVALID_COMMAND, EC_BAD_RPM, EC_SINGLE_ONLY,
    EC_BOUND, EC_STOP_REQUESTED
} EcResult;

typedef struct {
    uint16_t id;
    EcState state;
    EcResult result;
    uint8_t online, ready, error, test_error, stop_confirmed;
    int8_t target_rpm;
    uint16_t watchdog_ms, good_samples;
    float rpm, position_deg, current_a, temperature_c, peak_rpm;
    uint32_t rx_count, tx_failed, timeouts;
} EcMotor;

typedef struct {
    /* Watch inputs: set parameters first, write cmd last. */
    uint32_t cmd;           /* 1 read ID, 2 write ID, 3 jog, 4 stop, 5 stop bus, 6 bind */
    uint32_t id;            /* Selected motor ID, not an array index */
    int32_t test_rpm;       /* Signed integer, magnitude 1..5 */
    uint32_t slot;          /* cmd 6: bind selected ID to slot 0..7 */
    uint32_t single;        /* 1 only with one physically isolated motor */
    uint32_t new_id;
    /* Status */
    EcState state;
    EcResult result;
    uint16_t found_id;
    uint8_t write_ack, online_count;
    uint32_t can_esr;
    EcMotor motor[EC_SLOTS];
} EcPort;

extern volatile EcPort ec;    /* CAN1 */
extern volatile EcPort ec2;   /* CAN2 */
extern volatile uint32_t ec_stop_request; /* Watch: 1 stops both buses */

void ec_init(void);
void ec_task(void);

/* Call from the main loop only. EC_BUSY means a test was accepted.
 * Consult ec_get(...)->result for the final outcome. */
const volatile EcMotor *ec_get(CanBus bus, uint16_t id);
EcResult ec_bind(CanBus bus, unsigned slot, uint16_t id);
EcResult ec_jog(CanBus bus, uint16_t id, int rpm);
EcResult ec_stop(CanBus bus, uint16_t id);
void ec_stop_all(void);
#endif
