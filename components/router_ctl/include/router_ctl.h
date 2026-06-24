/**
 * router_ctl.h — BLE control-link codec (router <-> mobile app).
 *
 * Pure, transport-agnostic translation between the app's CMD/EVT/DEV byte
 * payloads (carried over BLE by router_ble.*) and utlp_router_* actions.
 * No NimBLE, FreeRTOS or locking lives here, so it is host-unit-testable;
 * the caller (main) owns the BLE wiring and serialises router access.
 *
 *   CMD  (app -> router)   router_ctl_on_cmd()    parse + dispatch
 *   EVT  (router -> app)   router_ctl_enc_*()     encode notification
 *   DEV  (app reads)       router_ctl_devsnap()   encode registry snapshot
 */
#ifndef ROUTER_CTL_H
#define ROUTER_CTL_H

#include <stdint.h>
#include "utlp_router.h"

/* ---- CMD opcodes: app -> router (CMD characteristic) ------------- */
enum {
    CTL_ARM_PAIR    = 0x01,
    CTL_DISARM_PAIR = 0x02,
    CTL_PAIR_OK     = 0x03,  /* + u32 static_id                     */
    CTL_UNPAIR      = 0x04,  /* + u8 addr                           */
    CTL_SET_GROUPS  = 0x05,  /* + u8 addr, u8[UTLP_GROUP_BYTES]     */
    CTL_EFFECT      = 0x06,  /* + u8 mode, u8 target, utlp_effect_t */
    CTL_DMX         = 0x07,  /* + u16 universe, u8 len, data[]      */
    CTL_STATUS_REQ  = 0x08,  /* + u8 addr                           */
    CTL_PAIR_ALL    = 0x09,  /* enrol all discovered tubes at once  */
    CTL_AUTO_PAIR   = 0x0A,  /* + u8 enable (assign on sight)       */
};

/* ---- EVT opcodes: router -> app (EVT notify) -------------------- */
enum {
    EVT_JOINED = 0x81,  /* u32 static_id, u8 addr, i8 rssi          */
    EVT_LOST   = 0x82,  /* u8 addr                                  */
    EVT_STATUS = 0x83,  /* u8 addr, utlp_status_t                   */
};

/* Encoded EVT message lengths — size notify buffers with these. */
#define ROUTER_CTL_EVT_JOINED_LEN  7u
#define ROUTER_CTL_EVT_LOST_LEN    2u
#define ROUTER_CTL_EVT_STATUS_LEN  (2u + sizeof(utlp_status_t))
#define ROUTER_CTL_EVT_MAX_LEN     ROUTER_CTL_EVT_STATUS_LEN

/* Effects are scheduled this many router ticks (µs) in the future so the
 * downlink reaches every tube before the render instant (~2x the 25 ms
 * superframe). Keep in step with main's SUPERFRAME_MS. */
#define ROUTER_CTL_EFFECT_LEAD_TICKS  50000u

/* Parse one CMD payload from the app and apply it to the router. The caller
 * holds the router lock. Unknown or too-short commands are ignored.
 * Returns 1 if the command mutated persistent state (pairing, grouping or
 * the auto-pair flag) so the caller can re-save the registry to NVS;
 * returns 0 for transient commands (effects, DMX, status polls). */
int  router_ctl_on_cmd(utlp_router_t *r, const uint8_t *p, uint16_t len);

/* Encode the device-registry snapshot for a DEV read into out (<= max).
 * Returns the number of bytes written. Caller holds the router lock.
 * Layout: u8 count, then per device:
 *   static_id(4) addr(1) groups(UTLP_GROUP_BYTES) type(1) rssi(1) online(1). */
uint16_t router_ctl_devsnap(const utlp_router_t *r, uint8_t *out, uint16_t max);

/* EVT encoders. Each writes a complete notification into out (size it with
 * the matching ROUTER_CTL_EVT_*_LEN macro) and returns the byte count. */
uint16_t router_ctl_enc_joined(const utlp_device_rec_t *d, uint8_t *out);
uint16_t router_ctl_enc_lost(uint8_t addr, uint8_t *out);
uint16_t router_ctl_enc_status(uint8_t addr, const utlp_status_t *s,
                               uint8_t *out);

#endif /* ROUTER_CTL_H */
