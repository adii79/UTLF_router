/**
 * utlp_router.h — UTLP Router (master) API. Runs on the ESP32-S3.
 *
 * The router owns the medium. It emits beacons, schedules all downlink
 * traffic, polls devices for uplink, repeats DMX, and distributes synced
 * effects. Device uplinks arrive through utlp_router_on_rx().
 */
#ifndef UTLP_ROUTER_H
#define UTLP_ROUTER_H

#include "utlp_protocol.h"
#include "utlp_phy.h"

#define UTLP_MAX_DEVICES   64u

typedef enum {
    UTLP_ROUTER_IDLE,
    UTLP_ROUTER_PAIRING,
    UTLP_ROUTER_OPERATIONAL
} utlp_router_state_t;

/* One row in the router's device registry. */
typedef struct {
    utlp_uuid_t uuid;            /* static_id + group_mask        */
    uint8_t     short_addr;
    uint8_t     dev_type;
    int8_t      last_rssi;
    uint8_t     last_lqi;
    uint32_t    last_seen_tick;
    bool        online;
} utlp_device_rec_t;

typedef struct {
    utlp_router_state_t state;
    uint32_t            tick;        /* master clock                 */
    uint32_t            net_seed;
    uint16_t            sf_id;       /* superframe counter           */
    uint8_t             seq;         /* outgoing sequence            */
    uint8_t             poll_cursor; /* round-robin uplink owner     */
    uint8_t             dev_count;
    bool                auto_pair;   /* assign each advertiser on sight */
    utlp_device_rec_t   devices[UTLP_MAX_DEVICES];
} utlp_router_t;

/* A device record whose short_addr is still UTLP_ADDR_BROADCAST has been
 * heard (discovered) but not yet enrolled with a runtime address.       */
#define UTLP_REC_DISCOVERED(d)  ((d)->short_addr == UTLP_ADDR_BROADCAST)

/* --- lifecycle --------------------------------------------------- */
void     utlp_router_init(utlp_router_t *r, uint32_t net_seed);
void     utlp_router_tick(utlp_router_t *r);   /* call once per superframe */

/* --- pairing ----------------------------------------------------- */
void     utlp_router_enter_pair_mode(utlp_router_t *r);
void     utlp_router_exit_pair_mode(utlp_router_t *r);
int      utlp_router_pair_device(utlp_router_t *r, uint32_t static_id);
int      utlp_router_unpair(utlp_router_t *r, uint8_t short_addr);

/* Re-insert a previously enrolled device into the registry WITHOUT
 * transmitting an ASSIGN — used to repopulate the registry from NVS on
 * boot (the tube keeps its own assignment and re-syncs off beacons). The
 * record starts offline until it answers a poll. Returns 0 on success,
 * -1 if the table is full or static_id/short_addr already present.      */
int      utlp_router_restore_device(utlp_router_t *r, uint32_t static_id,
                                    uint8_t short_addr, uint8_t dev_type,
                                    const utlp_group_mask_t *group_mask);

/* Bulk-enrol every discovered-but-unassigned tube in one sweep (the
 * "lock"/pair-all action). Returns the number newly assigned.        */
int      utlp_router_pair_all(utlp_router_t *r);

/* When enabled, every advertiser heard in pair mode is assigned a
 * short address on sight, with no per-device confirmation.           */
void     utlp_router_set_auto_pair(utlp_router_t *r, bool enable);

/* --- device registry (TX handler: get all devices) -------------- */
uint8_t                  utlp_router_device_count(const utlp_router_t *r);
const utlp_device_rec_t *utlp_router_get_device(const utlp_router_t *r,
                                                uint8_t idx);
const utlp_device_rec_t *utlp_router_find(const utlp_router_t *r,
                                          uint8_t short_addr);

/* --- grouping / zone mapping ------------------------------------ */
int      utlp_router_set_groups(utlp_router_t *r, uint8_t short_addr,
                                const utlp_group_mask_t *group_mask);

/* --- downlink TX (command management) --------------------------- */
int      utlp_router_unicast(utlp_router_t *r, uint8_t addr, uint8_t op,
                             const void *p, uint8_t len, bool ack_req);
int      utlp_router_groupcast(utlp_router_t *r, uint8_t group, uint8_t op,
                               const void *p, uint8_t len);
int      utlp_router_broadcast(utlp_router_t *r, uint8_t op,
                               const void *p, uint8_t len);

/* --- DMX repeat (requirement 13) -------------------------------- */
int      utlp_router_send_dmx(utlp_router_t *r, uint16_t universe,
                              const uint8_t *data, uint16_t len);

/* --- synced effect (requirement 1) ------------------------------ */
int      utlp_router_schedule_effect(utlp_router_t *r, uint8_t target,
                                     utlp_addr_mode_t mode,
                                     const utlp_effect_t *fx,
                                     uint32_t delay_ticks);

/* --- time & sync ------------------------------------------------- */
void     utlp_router_emit_beacon(utlp_router_t *r);
uint32_t utlp_router_now(const utlp_router_t *r);
uint8_t  utlp_router_hop_channel(const utlp_router_t *r);

/* --- RX entry: device uplinks land here ------------------------- */
void     utlp_router_on_rx(utlp_router_t *r, const utlp_frame_t *f,
                           uint8_t len, int8_t rssi, uint8_t lqi);

/* Platform hooks (utlp_phy_*) are declared in utlp_phy.h, included
 * above; implement them against the CC1101 on the ESP32. */

#endif /* UTLP_ROUTER_H */
