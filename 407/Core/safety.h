#ifndef GC_SAFETY_H
#define GC_SAFETY_H
#include "wire.h"
#define LINK_VERSION 2u
#define CMD_TIMEOUT_US 200000u
#define ARM_ZERO_AGE_US 100000u
#define CMD_LIMIT_STEPS_S 4000
enum { SAFE_DISARMED = 0, SAFE_READY = 1, SAFE_ARMED = 2, SAFE_FAULT = 3 };
enum { CONTROL_HELLO = 1, CONTROL_ARM = 2, CONTROL_DISARM = 3, CONTROL_CLEAR = 4 };
enum { FAULT_TIMEOUT = 1, FAULT_RX = 2, FAULT_CAN = 4, FAULT_PLATFORM = 8 };
enum { CAP_BENCH = 1, CAP_IMU = 2, CAP_MOTION = 4 };
typedef struct {
    uint8_t state, have_seq, have_zero;
    uint16_t faults, last_seq;
    uint32_t token, nonce, boot_id, last_cmd_us, zero_us, rejected, stop_epoch;
    int16_t wheel[4];
} Safety;
void safety_init(Safety *s, uint32_t boot_id);
void safety_fault(Safety *s, uint16_t faults);
void safety_tick(Safety *s, uint32_t now_us);
int safety_receive(Safety *s, const WireFrame *f, uint32_t now_us, uint16_t live_faults);
void safety_status(const Safety *s, WireFrame *f, uint32_t now_us, uint8_t capabilities,
                   uint32_t rx_errors);
#endif
