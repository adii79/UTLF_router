/**
 * utlp_device.h — UTLP Device (slave) API. Runs on the STM32 tube.
 *
 * REFERENCE ONLY on the ESP32 router build: this header describes the
 * slave-side contract and is shipped here so both ends share one source
 * of truth. It is NOT compiled into the router firmware.
 *
 * The device listens. It transmits only when advertising in pair mode or
 * when explicitly polled. It disciplines its clock to router beacons and
 * arms scheduled effects against router time so all tubes render in sync.
 */
#ifndef UTLP_DEVICE_H
#define UTLP_DEVICE_H

#include "utlp_protocol.h"

typedef enum {
    UTLP_DEV_BOOT,
    UTLP_DEV_UNPAIRED,
    UTLP_DEV_PAIRING,    /* advertising on the pair channel   */
    UTLP_DEV_SYNCED      /* paired + clock locked             */
} utlp_dev_state_t;

typedef struct {
    utlp_dev_state_t state;
    utlp_uuid_t      uuid;          /* static_id + group_mask        */
    uint8_t          short_addr;
    uint8_t          dev_type;
    uint32_t         net_seed;
    uint8_t          seq;
    uint8_t          miss_count;    /* consecutive beacons missed    */

    /* clock discipline */
    int64_t          clock_offset;  /* router_now = local + offset   */
    int32_t          skew_ppm;      /* EWMA-corrected drift          */
    uint32_t         last_beacon_local;
    uint16_t         hop_index;

    /* one pending scheduled effect */
    bool             fx_pending;
    uint32_t         fx_apply_at;   /* in router time                */
    utlp_effect_t    fx;
} utlp_device_t;

/* --- lifecycle --------------------------------------------------- */
void     utlp_device_init(utlp_device_t *d, uint32_t static_id,
                          uint8_t dev_type);
void     utlp_device_poll(utlp_device_t *d);  /* main-loop service    */

/* --- pairing (user button) -------------------------------------- */
void     utlp_device_enter_pair_mode(utlp_device_t *d);

/* --- RX entry: called from the CC1101 RX path ------------------- */
/* rx_timestamp is the local tick latched in the GDO0 ISR.          */
void     utlp_device_on_rx(utlp_device_t *d, const utlp_frame_t *f,
                           uint8_t len, int8_t rssi, uint8_t lqi,
                           uint32_t rx_timestamp);

/* --- clock ------------------------------------------------------- */
uint32_t utlp_device_router_now(const utlp_device_t *d);
bool     utlp_device_is_synced(const utlp_device_t *d);
uint8_t  utlp_device_hop_channel(const utlp_device_t *d);

/* --- address filtering helper ----------------------------------- */
bool     utlp_device_accepts(const utlp_device_t *d,
                             const utlp_hdr_t *h);

/* ----------------------------------------------------------------- */
/* Application hooks — implement in the render engine / sensors.     */
/* ----------------------------------------------------------------- */
extern void utlp_apply_effect(const utlp_effect_t *fx);
extern void utlp_apply_dmx(uint16_t universe, uint16_t offset,
                           const uint8_t *data, uint8_t len);
extern void utlp_apply_cmd(uint8_t cmd_id, const uint8_t *args, uint8_t len);
extern void utlp_fill_status(utlp_status_t *s);

/* ----------------------------------------------------------------- */
/* Platform hooks — implement against the CC1101 on the STM32.       */
/* ----------------------------------------------------------------- */
extern int      utlp_phy_send(const uint8_t *buf, uint8_t len);
extern void     utlp_phy_set_channel(uint8_t ch);
extern uint32_t utlp_phy_timestamp(void);   /* GDO0-latched tick     */

#endif /* UTLP_DEVICE_H */
