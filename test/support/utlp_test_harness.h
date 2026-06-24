/**
 * utlp_test_harness.h — shared spies for the UTLP router unit tests.
 *
 * Captures every frame handed to utlp_phy_send(), drives a controllable
 * router clock, and counts router->app events. Wired up in each test's
 * setUp() via CMock *_StubWithCallback / *_Ignore.
 */
#ifndef UTLP_TEST_HARNESS_H
#define UTLP_TEST_HARNESS_H

#include <stdint.h>
#include "utlp_protocol.h"
#include "utlp_router.h"

#define CAP_MAX 64

/* Captured transmit log. */
extern uint8_t  g_tx[CAP_MAX][UTLP_MAX_FRAME];
extern uint8_t  g_txlen[CAP_MAX];
extern int      g_txn;

/* Controllable router tick returned by utlp_phy_timestamp(). */
extern uint32_t g_now;

/* Event counters. */
extern int      g_joined;
extern int      g_lost;
extern int      g_status;
extern uint8_t  g_status_addr;

void phy_capture_reset(void);

/* CMock callbacks (signatures match the mocked prototypes + cmock arg). */
int      phy_send_cb(const uint8_t *buf, uint8_t len, int cmock_num_calls);
uint32_t phy_now_cb(int cmock_num_calls);
void     evt_joined_cb(const utlp_device_rec_t *d, int cmock_num_calls);
void     evt_lost_cb(const utlp_device_rec_t *d, int cmock_num_calls);
void     evt_status_cb(uint8_t addr, const utlp_status_t *s, int cmock_num_calls);

/* Index of the nth (0-based) captured frame carrying `opcode`, or -1. */
int      cap_find_op(uint8_t opcode, int nth);
/* Count of captured frames carrying `opcode`. */
int      cap_count_op(uint8_t opcode);
/* Pointer to a captured frame's payload (past the 5-byte header). */
const uint8_t *cap_payload(int idx);

#endif /* UTLP_TEST_HARNESS_H */
