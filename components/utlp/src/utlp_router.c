/**
 * utlp_router.c — UTLP master (router) state machine + scheduler.
 *
 * Portable C. The only platform coupling is through the three extern
 * utlp_phy_* hooks (implemented by the CC1101 driver) and the optional
 * weak event callbacks below (implemented by the BLE / app layer).
 */
#include "utlp_router.h"
#include "utlp_events.h"

#include <string.h>
#include <stddef.h>

/* ------------------------------------------------------------------ */
/* Weak event callbacks — overridden by the application (e.g. BLE).   */
/* Default no-ops so the protocol core links standalone. In the host  */
/* unit-test build the mock provides these, so skip the weak defs.    */
/* ------------------------------------------------------------------ */
#ifndef UTLP_UNIT_TEST
__attribute__((weak)) void utlp_evt_device_joined(const utlp_device_rec_t *d) { (void)d; }
__attribute__((weak)) void utlp_evt_device_lost(const utlp_device_rec_t *d)   { (void)d; }
__attribute__((weak)) void utlp_evt_status(uint8_t addr, const utlp_status_t *s) { (void)addr; (void)s; }
#endif

/* ------------------------------------------------------------------ */
/* Internal helpers                                                   */
/* ------------------------------------------------------------------ */

/* Assemble hdr+payload into a flat buffer and hand it to the PHY.    */
static int tx_frame(utlp_router_t *r, utlp_addr_mode_t am, uint8_t dest,
                    uint8_t op, bool ack_req, const void *p, uint8_t len)
{
    if (len > UTLP_MAX_PAYLOAD) {
        return -1;
    }
    uint8_t buf[UTLP_MAX_FRAME];
    utlp_hdr_t *h = (utlp_hdr_t *)buf;
    h->fctrl  = utlp_make_fctrl(am, ack_req, /*uplink=*/false);
    h->dest   = dest;
    h->src    = UTLP_ADDR_ROUTER;
    h->seq    = r->seq++;
    h->opcode = op;
    if (len && p) {
        memcpy(buf + UTLP_HDR_LEN, p, len);
    }
    return utlp_phy_send(buf, (uint8_t)(UTLP_HDR_LEN + len));
}

static utlp_device_rec_t *find_mut(utlp_router_t *r, uint8_t addr)
{
    for (uint8_t i = 0; i < r->dev_count; i++) {
        if (r->devices[i].short_addr == addr) {
            return &r->devices[i];
        }
    }
    return NULL;
}

static utlp_device_rec_t *find_by_static(utlp_router_t *r, uint32_t sid)
{
    for (uint8_t i = 0; i < r->dev_count; i++) {
        if (r->devices[i].uuid.static_id == sid) {
            return &r->devices[i];
        }
    }
    return NULL;
}

/* Allocate the next free short address (1..MAX). 0 is the router. */
static uint8_t alloc_addr(utlp_router_t *r)
{
    for (uint8_t a = 1; a < UTLP_MAX_DEVICES; a++) {
        if (find_mut(r, a) == NULL) {
            return a;
        }
    }
    return UTLP_ADDR_BROADCAST; /* full */
}

/* Give a record a runtime short address (if it still needs one) and
 * broadcast its ASSIGN. ASSIGN is broadcast-addressed because the tube
 * has no short address yet — it self-selects on the echoed static_id.
 * Returns 0 on success, -1 if the address space is full.             */
static int assign_device(utlp_router_t *r, utlp_device_rec_t *d)
{
    if (UTLP_REC_DISCOVERED(d)) {
        d->short_addr = alloc_addr(r);
        if (d->short_addr == UTLP_ADDR_BROADCAST) {
            return -1; /* full */
        }
    }
    d->online         = true;
    d->last_seen_tick = r->tick;

    utlp_assign_t a = {
        .static_id  = d->uuid.static_id,
        .short_addr = d->short_addr,
        .group_mask = d->uuid.group_mask,
        .net_seed   = r->net_seed,
    };
    return tx_frame(r, UTLP_AM_BROADCAST, UTLP_ADDR_BROADCAST,
                    UTLP_OP_ASSIGN, /*ack_req=*/true, &a, sizeof(a));
}

/* ------------------------------------------------------------------ */
/* Lifecycle                                                          */
/* ------------------------------------------------------------------ */
void utlp_router_init(utlp_router_t *r, uint32_t net_seed)
{
    memset(r, 0, sizeof(*r));
    r->state       = UTLP_ROUTER_OPERATIONAL;
    r->net_seed    = net_seed;
    r->poll_cursor = 0;
    r->tick        = utlp_phy_timestamp();
}

/* One superframe: beacon -> (downlink handled by app between ticks)
 * -> poll one device for uplink -> advance the channel hop.          */
void utlp_router_tick(utlp_router_t *r)
{
    r->tick = utlp_phy_timestamp();
    r->sf_id++;

    /* Land on the channel for this superframe before transmitting.   */
    utlp_phy_set_channel(utlp_router_hop_channel(r));

    utlp_router_emit_beacon(r);

    /* Uplink: poll exactly one online device, round-robin, so two
     * slaves never contend for the half-duplex medium.               */
    if (r->dev_count > 0) {
        for (uint8_t n = 0; n < r->dev_count; n++) {
            r->poll_cursor = (uint8_t)((r->poll_cursor + 1) % r->dev_count);
            utlp_device_rec_t *d = &r->devices[r->poll_cursor];
            tx_frame(r, UTLP_AM_UNICAST, d->short_addr,
                     UTLP_OP_POLL, /*ack_req=*/true, NULL, 0);

            /* Liveness: a device that misses too long is dropped. */
            uint32_t age = r->tick - d->last_seen_tick;
            if (d->online && age > (uint32_t)UTLP_MISS_LIMIT * 25000u) {
                d->online = false;
                utlp_evt_device_lost(d);
            }
            break; /* one poll per superframe */
        }
    }
}

/* ------------------------------------------------------------------ */
/* Pairing                                                            */
/* ------------------------------------------------------------------ */
void utlp_router_enter_pair_mode(utlp_router_t *r)
{
    r->state = UTLP_ROUTER_PAIRING;
    utlp_phy_set_channel(UTLP_PAIR_CHANNEL);
}

void utlp_router_exit_pair_mode(utlp_router_t *r)
{
    r->state = UTLP_ROUTER_OPERATIONAL;
}

/* Promote a heard advertiser (by static id) into the registry and
 * hand it a runtime short address + group assignment.                */
int utlp_router_pair_device(utlp_router_t *r, uint32_t static_id)
{
    utlp_device_rec_t *d = find_by_static(r, static_id);
    if (d == NULL) {
        if (r->dev_count >= UTLP_MAX_DEVICES) {
            return -1;
        }
        d = &r->devices[r->dev_count++];
        memset(d, 0, sizeof(*d));
        d->uuid.static_id = static_id;
        d->short_addr     = UTLP_ADDR_BROADCAST; /* assign below */
    }
    int rc = assign_device(r, d);
    if (rc != 0 && UTLP_REC_DISCOVERED(d)) {
        return rc; /* address space full */
    }
    utlp_evt_device_joined(d);
    return rc;
}

/* Bulk-enrol every discovered tube in one sweep. Each still gets its
 * own ASSIGN frame on the half-duplex medium, but it's one operation
 * for the operator — no per-device confirmation.                     */
int utlp_router_pair_all(utlp_router_t *r)
{
    int count = 0;
    for (uint8_t i = 0; i < r->dev_count; i++) {
        utlp_device_rec_t *d = &r->devices[i];
        if (!UTLP_REC_DISCOVERED(d)) {
            continue; /* already enrolled */
        }
        if (assign_device(r, d) == 0) {
            count++;
            utlp_evt_device_joined(d);
        } else {
            break; /* address space full */
        }
    }
    return count;
}

void utlp_router_set_auto_pair(utlp_router_t *r, bool enable)
{
    r->auto_pair = enable;
}

/* Repopulate a row from persisted state. No ASSIGN is sent: the tube
 * already holds this assignment from before the reboot and re-locks off
 * the next beacons. It comes back offline and flips online on its first
 * poll/status reply (see the RX handler).                              */
int utlp_router_restore_device(utlp_router_t *r, uint32_t static_id,
                               uint8_t short_addr, uint8_t dev_type,
                               const utlp_group_mask_t *group_mask)
{
    if (short_addr == UTLP_ADDR_ROUTER || short_addr == UTLP_ADDR_BROADCAST) {
        return -1;
    }
    if (r->dev_count >= UTLP_MAX_DEVICES) {
        return -1;
    }
    if (find_by_static(r, static_id) || find_mut(r, short_addr)) {
        return -1; /* already present */
    }
    utlp_device_rec_t *d = &r->devices[r->dev_count++];
    memset(d, 0, sizeof(*d));
    d->uuid.static_id = static_id;
    d->short_addr     = short_addr;
    d->dev_type       = dev_type;
    if (group_mask) {
        d->uuid.group_mask = *group_mask;
    }
    d->online         = false;
    d->last_seen_tick = r->tick;
    return 0;
}

int utlp_router_unpair(utlp_router_t *r, uint8_t short_addr)
{
    utlp_device_rec_t *d = find_mut(r, short_addr);
    if (d == NULL) {
        return -1;
    }
    tx_frame(r, UTLP_AM_UNICAST, short_addr, UTLP_OP_UNPAIR, true, NULL, 0);
    /* compact the registry */
    uint8_t idx = (uint8_t)(d - r->devices);
    for (uint8_t i = idx; i + 1 < r->dev_count; i++) {
        r->devices[i] = r->devices[i + 1];
    }
    r->dev_count--;
    return 0;
}

/* ------------------------------------------------------------------ */
/* Registry                                                           */
/* ------------------------------------------------------------------ */
uint8_t utlp_router_device_count(const utlp_router_t *r)
{
    return r->dev_count;
}

const utlp_device_rec_t *utlp_router_get_device(const utlp_router_t *r,
                                                uint8_t idx)
{
    return (idx < r->dev_count) ? &r->devices[idx] : NULL;
}

const utlp_device_rec_t *utlp_router_find(const utlp_router_t *r,
                                          uint8_t short_addr)
{
    return find_mut((utlp_router_t *)r, short_addr);
}

/* ------------------------------------------------------------------ */
/* Grouping                                                           */
/* ------------------------------------------------------------------ */
int utlp_router_set_groups(utlp_router_t *r, uint8_t short_addr,
                           const utlp_group_mask_t *group_mask)
{
    utlp_device_rec_t *d = find_mut(r, short_addr);
    if (d == NULL || group_mask == NULL) {
        return -1;
    }
    d->uuid.group_mask = *group_mask;
    utlp_assign_t a = {
        .static_id  = d->uuid.static_id,
        .short_addr = d->short_addr,
        .group_mask = *group_mask,
        .net_seed   = r->net_seed,
    };
    return tx_frame(r, UTLP_AM_UNICAST, short_addr, UTLP_OP_ASSIGN,
                    true, &a, sizeof(a));
}

/* ------------------------------------------------------------------ */
/* Downlink TX                                                        */
/* ------------------------------------------------------------------ */
int utlp_router_unicast(utlp_router_t *r, uint8_t addr, uint8_t op,
                        const void *p, uint8_t len, bool ack_req)
{
    return tx_frame(r, UTLP_AM_UNICAST, addr, op, ack_req, p, len);
}

int utlp_router_groupcast(utlp_router_t *r, uint8_t group, uint8_t op,
                          const void *p, uint8_t len)
{
    if (group >= UTLP_MAX_GROUPS) {
        return -1;
    }
    return tx_frame(r, UTLP_AM_GROUPCAST, group, op, /*ack_req=*/false, p, len);
}

int utlp_router_broadcast(utlp_router_t *r, uint8_t op,
                          const void *p, uint8_t len)
{
    return tx_frame(r, UTLP_AM_BROADCAST, UTLP_ADDR_BROADCAST, op,
                    /*ack_req=*/false, p, len);
}

/* ------------------------------------------------------------------ */
/* DMX repeat — slice a universe into FIFO-sized broadcast frames.    */
/* ------------------------------------------------------------------ */
int utlp_router_send_dmx(utlp_router_t *r, uint16_t universe,
                         const uint8_t *data, uint16_t len)
{
    uint16_t off = 0;
    while (off < len) {
        utlp_dmx_t slice;
        uint8_t chunk = (uint8_t)((len - off) > sizeof(slice.data)
                                  ? sizeof(slice.data) : (len - off));
        slice.universe = universe;
        slice.offset   = off;
        slice.len      = chunk;
        memcpy(slice.data, data + off, chunk);

        uint8_t plen = (uint8_t)(offsetof(utlp_dmx_t, data) + chunk);
        int rc = tx_frame(r, UTLP_AM_BROADCAST, UTLP_ADDR_BROADCAST,
                          UTLP_OP_DMX, /*ack_req=*/false, &slice, plen);
        if (rc != 0) {
            return rc;
        }
        off += chunk;
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/* Synced effect — stamp a future render tick and ship it.            */
/* ------------------------------------------------------------------ */
int utlp_router_schedule_effect(utlp_router_t *r, uint8_t target,
                                utlp_addr_mode_t mode,
                                const utlp_effect_t *fx,
                                uint32_t delay_ticks)
{
    utlp_effect_t e = *fx;
    e.t_future = utlp_router_now(r) + delay_ticks;
    if (e.phase_seed == 0) {
        e.phase_seed = r->net_seed ^ e.t_future;
    }
    uint8_t dest = (mode == UTLP_AM_BROADCAST) ? UTLP_ADDR_BROADCAST : target;
    return tx_frame(r, mode, dest, UTLP_OP_EFFECT,
                    /*ack_req=*/false, &e, sizeof(e));
}

/* ------------------------------------------------------------------ */
/* Time & sync                                                        */
/* ------------------------------------------------------------------ */
void utlp_router_emit_beacon(utlp_router_t *r)
{
    uint8_t owner = (r->dev_count > 0)
                  ? r->devices[r->poll_cursor].short_addr
                  : UTLP_ADDR_BROADCAST;
    utlp_beacon_t b = {
        .t_now      = utlp_router_now(r),
        .sf_id      = r->sf_id,
        .hop_index  = utlp_router_hop_channel(r),
        .slot_owner = owner,
        .flags      = (uint8_t)r->state,
    };
    tx_frame(r, UTLP_AM_BROADCAST, UTLP_ADDR_BROADCAST, UTLP_OP_BEACON,
             /*ack_req=*/false, &b, sizeof(b));
}

uint32_t utlp_router_now(const utlp_router_t *r)
{
    (void)r;
    return utlp_phy_timestamp();
}

/* Deterministic channel hop seeded by net_seed + superframe id. The
 * slaves run the identical LCG so both ends agree per superframe.    */
uint8_t utlp_router_hop_channel(const utlp_router_t *r)
{
    if (r->state == UTLP_ROUTER_PAIRING) {
        return UTLP_PAIR_CHANNEL;
    }
    uint32_t x = r->net_seed + (uint32_t)r->sf_id * 2654435761u;
    x ^= x >> 15;
    x *= 0x2c1b3c6du;
    x ^= x >> 12;
    /* Restrict to a small legal channel set; channel 0 is reserved
     * for pairing, so map into 1..49. */
    return (uint8_t)(1u + (x % 49u));
}

/* ------------------------------------------------------------------ */
/* RX — device uplinks land here (called from the CC1101 RX path).    */
/* ------------------------------------------------------------------ */
void utlp_router_on_rx(utlp_router_t *r, const utlp_frame_t *f,
                       uint8_t len, int8_t rssi, uint8_t lqi)
{
    if (len < UTLP_HDR_LEN) {
        return;
    }
    const utlp_hdr_t *h = &f->hdr;
    if (!UTLP_OP_IS_UPLINK(h->opcode)) {
        return; /* ignore reflected downlink */
    }
    uint8_t plen = (uint8_t)(len - UTLP_HDR_LEN);

    switch (h->opcode) {
    case UTLP_OP_ADV: {
        if (plen < sizeof(utlp_adv_t)) {
            return;
        }
        const utlp_adv_t *adv = (const utlp_adv_t *)f->payload;
        /* Only auto-register advertisers while in pair mode. */
        if (r->state == UTLP_ROUTER_PAIRING) {
            utlp_device_rec_t *d = find_by_static(r, adv->static_id);
            if (d == NULL && r->dev_count < UTLP_MAX_DEVICES) {
                d = &r->devices[r->dev_count++];
                memset(d, 0, sizeof(*d));
                d->uuid.static_id = adv->static_id;
                d->short_addr     = UTLP_ADDR_BROADCAST; /* unassigned */
            }
            if (d) {
                d->dev_type       = adv->dev_type;
                d->last_rssi      = rssi;
                d->last_lqi       = lqi;
                d->last_seen_tick = r->tick;
                /* Auto-pair: enrol on sight; otherwise just surface the
                 * discovery so the app can confirm (or pair-all later). */
                if (r->auto_pair && UTLP_REC_DISCOVERED(d)) {
                    assign_device(r, d);
                }
                utlp_evt_device_joined(d);
            }
        }
        break;
    }
    case UTLP_OP_STATUS_RESP: {
        if (plen < sizeof(utlp_status_t)) {
            return;
        }
        utlp_device_rec_t *d = find_mut(r, h->src);
        if (d) {
            d->last_rssi      = rssi;
            d->last_lqi       = lqi;
            d->last_seen_tick = r->tick;
            d->online         = true;
        }
        utlp_evt_status(h->src, (const utlp_status_t *)f->payload);
        break;
    }
    case UTLP_OP_ACK:
    case UTLP_OP_ASSIGN_ACK:
    case UTLP_OP_PAIR_ACK: {
        utlp_device_rec_t *d = find_mut(r, h->src);
        if (d) {
            d->last_rssi      = rssi;
            d->last_lqi       = lqi;
            d->last_seen_tick = r->tick;
            d->online         = true;
        }
        break;
    }
    default:
        break;
    }
}
