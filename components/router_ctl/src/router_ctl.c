/**
 * router_ctl.c — BLE control-link codec. See router_ctl.h.
 *
 * Moves bytes between the mobile app and the protocol core; the only outside
 * world it touches is utlp_router_*, which makes it host-testable with the
 * router mocked (see test/test_router_ctl.c).
 */
#include "router_ctl.h"

#include <string.h>

/* CMD handler: applies the arg bytes (a, n) to the router and returns 1 if it
 * mutated persistent state (so router_ctl_on_cmd re-saves), 0 otherwise. Each
 * handler validates its own length and is a no-op when the payload is short. */
typedef int (*router_ctl_handler_t)(utlp_router_t *r, const uint8_t *a,
                                    uint16_t n);

static int ctl_arm_pair(utlp_router_t *r, const uint8_t *a, uint16_t n)
{
    (void)a; (void)n;
    utlp_router_enter_pair_mode(r);
    return 0;
}

static int ctl_disarm_pair(utlp_router_t *r, const uint8_t *a, uint16_t n)
{
    (void)a; (void)n;
    utlp_router_exit_pair_mode(r);
    return 0;
}

static int ctl_pair_ok(utlp_router_t *r, const uint8_t *a, uint16_t n)
{
    if (n < 4) {
        return 0;
    }
    uint32_t sid;
    memcpy(&sid, a, 4);
    utlp_router_pair_device(r, sid);
    return 1;
}

static int ctl_unpair(utlp_router_t *r, const uint8_t *a, uint16_t n)
{
    if (n < 1) {
        return 0;
    }
    utlp_router_unpair(r, a[0]);
    return 1;
}

static int ctl_set_groups(utlp_router_t *r, const uint8_t *a, uint16_t n)
{
    if (n < 1 + UTLP_GROUP_BYTES) {
        return 0;
    }
    utlp_group_mask_t mask;
    memcpy(mask.bits, a + 1, UTLP_GROUP_BYTES);
    utlp_router_set_groups(r, a[0], &mask);
    return 1;
}

static int ctl_effect(utlp_router_t *r, const uint8_t *a, uint16_t n)
{
    if (n < 2 + sizeof(utlp_effect_t)) {
        return 0;
    }
    utlp_addr_mode_t mode = (utlp_addr_mode_t)a[0];
    uint8_t target = a[1];
    utlp_effect_t fx;
    memcpy(&fx, a + 2, sizeof(fx));
    utlp_router_schedule_effect(r, target, mode, &fx,
                                ROUTER_CTL_EFFECT_LEAD_TICKS);
    return 0;
}

static int ctl_dmx(utlp_router_t *r, const uint8_t *a, uint16_t n)
{
    if (n < 3) {
        return 0;
    }
    uint16_t universe;
    memcpy(&universe, a, 2);
    uint8_t dlen = a[2];
    if (n >= 3u + dlen) {
        utlp_router_send_dmx(r, universe, a + 3, dlen);
    }
    return 0;
}

static int ctl_status_req(utlp_router_t *r, const uint8_t *a, uint16_t n)
{
    if (n < 1) {
        return 0;
    }
    utlp_router_unicast(r, a[0], UTLP_OP_STATUS_REQ, NULL, 0, true);
    return 0;
}

static int ctl_pair_all(utlp_router_t *r, const uint8_t *a, uint16_t n)
{
    (void)a; (void)n;
    utlp_router_pair_all(r);
    return 1;
}

static int ctl_auto_pair(utlp_router_t *r, const uint8_t *a, uint16_t n)
{
    if (n < 1) {
        return 0;
    }
    utlp_router_set_auto_pair(r, a[0] != 0);
    return 1;
}

/* Opcode -> handler dispatch table, indexed directly by op byte. Gaps (and the
 * 0x00 / out-of-range slots) stay NULL and are ignored as unknown commands. */
static const router_ctl_handler_t ROUTER_CTL_HANDLERS[] = {
    [CTL_ARM_PAIR]    = ctl_arm_pair,
    [CTL_DISARM_PAIR] = ctl_disarm_pair,
    [CTL_PAIR_OK]     = ctl_pair_ok,
    [CTL_UNPAIR]      = ctl_unpair,
    [CTL_SET_GROUPS]  = ctl_set_groups,
    [CTL_EFFECT]      = ctl_effect,
    [CTL_DMX]         = ctl_dmx,
    [CTL_STATUS_REQ]  = ctl_status_req,
    [CTL_PAIR_ALL]    = ctl_pair_all,
    [CTL_AUTO_PAIR]   = ctl_auto_pair,
};

int router_ctl_on_cmd(utlp_router_t *r, const uint8_t *p, uint16_t len)
{
    if (len < 1) {
        return 0;
    }
    uint8_t op = p[0];
    const uint8_t *a = p + 1;
    uint16_t n = len - 1;

    if (op >= (sizeof(ROUTER_CTL_HANDLERS) / sizeof(ROUTER_CTL_HANDLERS[0])) ||
        !ROUTER_CTL_HANDLERS[op]) {
        return 0;
    }
    return ROUTER_CTL_HANDLERS[op](r, a, n);
}

uint16_t router_ctl_devsnap(const utlp_router_t *r, uint8_t *out, uint16_t max)
{
    if (max < 1) {
        return 0;
    }
    uint16_t pos = 0;
    uint8_t count = utlp_router_device_count(r);
    out[pos++] = count;
    for (uint8_t i = 0; i < count; i++) {
        const utlp_device_rec_t *d = utlp_router_get_device(r, i);
        if (!d || pos + 8 + UTLP_GROUP_BYTES > max) {
            break;
        }
        memcpy(&out[pos], &d->uuid.static_id, 4); pos += 4;
        out[pos++] = d->short_addr;
        memcpy(&out[pos], d->uuid.group_mask.bits, UTLP_GROUP_BYTES);
        pos += UTLP_GROUP_BYTES;
        out[pos++] = d->dev_type;
        out[pos++] = (uint8_t)d->last_rssi;
        out[pos++] = d->online ? 1 : 0;
    }
    return pos;
}

uint16_t router_ctl_enc_joined(const utlp_device_rec_t *d, uint8_t *out)
{
    out[0] = EVT_JOINED;
    memcpy(&out[1], &d->uuid.static_id, 4);
    out[5] = d->short_addr;
    out[6] = (uint8_t)d->last_rssi;
    return ROUTER_CTL_EVT_JOINED_LEN;
}

uint16_t router_ctl_enc_lost(uint8_t addr, uint8_t *out)
{
    out[0] = EVT_LOST;
    out[1] = addr;
    return ROUTER_CTL_EVT_LOST_LEN;
}

uint16_t router_ctl_enc_status(uint8_t addr, const utlp_status_t *s,
                               uint8_t *out)
{
    out[0] = EVT_STATUS;
    out[1] = addr;
    memcpy(&out[2], s, sizeof(*s));
    return ROUTER_CTL_EVT_STATUS_LEN;
}
