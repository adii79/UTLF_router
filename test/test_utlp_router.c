/**
 * test_utlp_router.c — unit tests for the UTLP master state machine.
 *
 * utlp_phy_* and utlp_evt_* are mocked (CMock); every transmitted frame
 * is captured by the harness so we assert on the exact bytes the router
 * puts on the wire.
 */
#include "unity.h"
#include "utlp_router.h"
#include "mock_utlp_phy.h"
#include "mock_utlp_events.h"
#include "utlp_test_harness.h"

#include <string.h>

static utlp_router_t r;

void setUp(void)
{
    phy_capture_reset();
    utlp_phy_send_StubWithCallback(phy_send_cb);
    utlp_phy_set_channel_Ignore();
    utlp_phy_timestamp_StubWithCallback(phy_now_cb);
    utlp_evt_device_joined_StubWithCallback(evt_joined_cb);
    utlp_evt_device_lost_StubWithCallback(evt_lost_cb);
    utlp_evt_status_StubWithCallback(evt_status_cb);
}

void tearDown(void) {}

/* ---- helpers ---------------------------------------------------- */
static uint8_t make_adv(utlp_frame_t *f, uint32_t sid)
{
    f->hdr.fctrl  = utlp_make_fctrl(UTLP_AM_UNICAST, false, true);
    f->hdr.dest   = UTLP_ADDR_ROUTER;
    f->hdr.src    = UTLP_ADDR_BROADCAST;
    f->hdr.seq    = 0;
    f->hdr.opcode = UTLP_OP_ADV;
    utlp_adv_t adv = { .static_id = sid, .dev_type = 7, .fw_major = 1,
                       .fw_minor = 2, .caps = 0, .pixel_count = 100 };
    memcpy(f->payload, &adv, sizeof(adv));
    return (uint8_t)(UTLP_HDR_LEN + sizeof(adv));
}

static const utlp_hdr_t *hdr(int idx) { return (const utlp_hdr_t *)g_tx[idx]; }

/* ---- lifecycle -------------------------------------------------- */
void test_init_starts_operational(void)
{
    utlp_router_init(&r, 0xAABBCCDDu);
    TEST_ASSERT_EQUAL(UTLP_ROUTER_OPERATIONAL, r.state);
    TEST_ASSERT_EQUAL_HEX32(0xAABBCCDDu, r.net_seed);
    TEST_ASSERT_EQUAL_UINT8(0, r.dev_count);
    TEST_ASSERT_FALSE(r.auto_pair);
}

/* ---- downlink framing ------------------------------------------- */
void test_unicast_builds_header_and_payload(void)
{
    utlp_router_init(&r, 1);
    uint8_t pl[3] = {0xDE, 0xAD, 0xBE};
    utlp_router_unicast(&r, 5, UTLP_OP_CMD, pl, sizeof(pl), true);

    TEST_ASSERT_EQUAL_INT(1, g_txn);
    TEST_ASSERT_EQUAL_UINT(UTLP_AM_UNICAST, hdr(0)->fctrl.bits.addr_mode);
    TEST_ASSERT_EQUAL_UINT(1, hdr(0)->fctrl.bits.ack_req);
    TEST_ASSERT_EQUAL_UINT(0, hdr(0)->fctrl.bits.direction); /* downlink */
    TEST_ASSERT_EQUAL_UINT8(5, hdr(0)->dest);
    TEST_ASSERT_EQUAL_UINT8(UTLP_ADDR_ROUTER, hdr(0)->src);
    TEST_ASSERT_EQUAL_UINT8(UTLP_OP_CMD, hdr(0)->opcode);
    TEST_ASSERT_EQUAL_UINT8(UTLP_HDR_LEN + 3, g_txlen[0]);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(pl, cap_payload(0), 3);
}

void test_sequence_number_increments(void)
{
    utlp_router_init(&r, 1);
    utlp_router_broadcast(&r, UTLP_OP_CMD, NULL, 0);
    utlp_router_broadcast(&r, UTLP_OP_CMD, NULL, 0);
    TEST_ASSERT_EQUAL_UINT8(0, hdr(0)->seq);
    TEST_ASSERT_EQUAL_UINT8(1, hdr(1)->seq);
}

void test_broadcast_and_groupcast_address_modes(void)
{
    utlp_router_init(&r, 1);
    utlp_router_broadcast(&r, UTLP_OP_CMD, NULL, 0);
    utlp_router_groupcast(&r, 3, UTLP_OP_CMD, NULL, 0);

    TEST_ASSERT_EQUAL_UINT(UTLP_AM_BROADCAST, hdr(0)->fctrl.bits.addr_mode);
    TEST_ASSERT_EQUAL_UINT8(UTLP_ADDR_BROADCAST, hdr(0)->dest);
    TEST_ASSERT_EQUAL_UINT(UTLP_AM_GROUPCAST, hdr(1)->fctrl.bits.addr_mode);
    TEST_ASSERT_EQUAL_UINT8(3, hdr(1)->dest);
}

void test_groupcast_rejects_out_of_range_group(void)
{
    utlp_router_init(&r, 1);
    int rc = utlp_router_groupcast(&r, UTLP_MAX_GROUPS, UTLP_OP_CMD, NULL, 0);
    TEST_ASSERT_EQUAL_INT(-1, rc);
    TEST_ASSERT_EQUAL_INT(0, g_txn);
}

/* ---- DMX slicing ------------------------------------------------ */
void test_send_dmx_slices_into_multiple_frames(void)
{
    utlp_router_init(&r, 1);
    uint8_t data[100];
    for (int i = 0; i < 100; i++) data[i] = (uint8_t)i;

    utlp_router_send_dmx(&r, 0x0002, data, sizeof(data));

    /* 100 bytes / 48-per-slice => 48 + 48 + 4 = three DMX frames. */
    TEST_ASSERT_EQUAL_INT(3, cap_count_op(UTLP_OP_DMX));

    const utlp_dmx_t *s0 = (const utlp_dmx_t *)cap_payload(cap_find_op(UTLP_OP_DMX, 0));
    const utlp_dmx_t *s2 = (const utlp_dmx_t *)cap_payload(cap_find_op(UTLP_OP_DMX, 2));
    TEST_ASSERT_EQUAL_UINT16(0x0002, s0->universe);
    TEST_ASSERT_EQUAL_UINT16(0, s0->offset);
    TEST_ASSERT_EQUAL_UINT8(48, s0->len);
    TEST_ASSERT_EQUAL_UINT16(96, s2->offset);
    TEST_ASSERT_EQUAL_UINT8(4, s2->len);
    TEST_ASSERT_EQUAL_HEX8(96, s2->data[0]);
}

/* ---- synced effect ---------------------------------------------- */
void test_schedule_effect_stamps_future_tick(void)
{
    utlp_router_init(&r, 0x11110000u);
    g_now = 1000;
    utlp_effect_t fx = {0};
    fx.effect_id = 9;
    utlp_router_schedule_effect(&r, 0, UTLP_AM_BROADCAST, &fx, 500);

    int i = cap_find_op(UTLP_OP_EFFECT, 0);
    TEST_ASSERT_NOT_EQUAL(-1, i);
    const utlp_effect_t *out = (const utlp_effect_t *)cap_payload(i);
    TEST_ASSERT_EQUAL_UINT8(9, out->effect_id);
    TEST_ASSERT_EQUAL_UINT32(1500, out->t_future);
    TEST_ASSERT_NOT_EQUAL(0, out->phase_seed); /* defaulted when zero */
}

void test_schedule_effect_preserves_nonzero_phase_seed(void)
{
    utlp_router_init(&r, 1);
    utlp_effect_t fx = {0};
    fx.phase_seed = 0xCAFEBABEu;
    utlp_router_schedule_effect(&r, 0, UTLP_AM_BROADCAST, &fx, 0);
    const utlp_effect_t *out =
        (const utlp_effect_t *)cap_payload(cap_find_op(UTLP_OP_EFFECT, 0));
    TEST_ASSERT_EQUAL_HEX32(0xCAFEBABEu, out->phase_seed);
}

/* ---- beacon & hopping ------------------------------------------- */
void test_emit_beacon_carries_clock_and_no_owner(void)
{
    utlp_router_init(&r, 1);
    g_now = 2000;
    utlp_router_emit_beacon(&r);

    int i = cap_find_op(UTLP_OP_BEACON, 0);
    TEST_ASSERT_NOT_EQUAL(-1, i);
    const utlp_beacon_t *b = (const utlp_beacon_t *)cap_payload(i);
    TEST_ASSERT_EQUAL_UINT32(2000, b->t_now);
    TEST_ASSERT_EQUAL_UINT8(UTLP_ADDR_BROADCAST, b->slot_owner);
}

void test_hop_channel_is_deterministic_and_bounded(void)
{
    utlp_router_init(&r, 0x12345678u);
    r.sf_id = 42;
    uint8_t a = utlp_router_hop_channel(&r);
    uint8_t b = utlp_router_hop_channel(&r);
    TEST_ASSERT_EQUAL_UINT8(a, b);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT8(1, a);
    TEST_ASSERT_LESS_OR_EQUAL_UINT8(49, a);
}

void test_hop_channel_is_pair_channel_while_pairing(void)
{
    utlp_router_init(&r, 1);
    utlp_router_enter_pair_mode(&r);
    TEST_ASSERT_EQUAL_UINT8(UTLP_PAIR_CHANNEL, utlp_router_hop_channel(&r));
}

void test_tick_emits_beacon_and_advances_superframe(void)
{
    utlp_router_init(&r, 1);
    uint16_t before = r.sf_id;
    utlp_router_tick(&r);
    TEST_ASSERT_EQUAL_UINT16(before + 1, r.sf_id);
    TEST_ASSERT_EQUAL_UINT8(UTLP_OP_BEACON, hdr(0)->opcode); /* beacon first */
}

/* ---- pairing ---------------------------------------------------- */
void test_pair_device_assigns_address_and_broadcasts_assign(void)
{
    utlp_router_init(&r, 0x99AABBCCu);
    int rc = utlp_router_pair_device(&r, 0x11223344u);
    TEST_ASSERT_EQUAL_INT(0, rc);
    TEST_ASSERT_EQUAL_UINT8(1, r.dev_count);
    TEST_ASSERT_EQUAL_UINT8(1, r.devices[0].short_addr);
    TEST_ASSERT_TRUE(r.devices[0].online);

    int i = cap_find_op(UTLP_OP_ASSIGN, 0);
    TEST_ASSERT_NOT_EQUAL(-1, i);
    TEST_ASSERT_EQUAL_UINT(UTLP_AM_BROADCAST, hdr(i)->fctrl.bits.addr_mode);
    const utlp_assign_t *a = (const utlp_assign_t *)cap_payload(i);
    TEST_ASSERT_EQUAL_HEX32(0x11223344u, a->static_id);
    TEST_ASSERT_EQUAL_UINT8(1, a->short_addr);
    TEST_ASSERT_EQUAL_HEX32(0x99AABBCCu, a->net_seed);
}

/* Regression: a device discovered via ADV (short_addr == 0xFF) must get
 * a real runtime address when paired, not the placeholder 0xFF. */
void test_pair_device_on_discovered_record_allocates_real_address(void)
{
    utlp_router_init(&r, 1);
    utlp_router_enter_pair_mode(&r);

    utlp_frame_t f;
    uint8_t len = make_adv(&f, 0xABCDEF01u);
    utlp_router_on_rx(&r, &f, len, -40, 90);
    TEST_ASSERT_EQUAL_UINT8(1, r.dev_count);
    TEST_ASSERT_EQUAL_UINT8(UTLP_ADDR_BROADCAST, r.devices[0].short_addr);

    g_txn = 0; /* ignore frames emitted during discovery */
    utlp_router_pair_device(&r, 0xABCDEF01u);

    TEST_ASSERT_EQUAL_UINT8(1, r.dev_count);   /* no duplicate row */
    TEST_ASSERT_EQUAL_UINT8(1, r.devices[0].short_addr);
    const utlp_assign_t *a =
        (const utlp_assign_t *)cap_payload(cap_find_op(UTLP_OP_ASSIGN, 0));
    TEST_ASSERT_EQUAL_UINT8(1, a->short_addr);
}

void test_pair_all_enrolls_every_discovered_device(void)
{
    utlp_router_init(&r, 1);
    utlp_router_enter_pair_mode(&r);

    utlp_frame_t f;
    utlp_router_on_rx(&r, &f, make_adv(&f, 0x100), -40, 90);
    utlp_router_on_rx(&r, &f, make_adv(&f, 0x200), -41, 90);
    utlp_router_on_rx(&r, &f, make_adv(&f, 0x300), -42, 90);
    TEST_ASSERT_EQUAL_UINT8(3, r.dev_count);

    g_txn = 0;
    int n = utlp_router_pair_all(&r);

    TEST_ASSERT_EQUAL_INT(3, n);
    TEST_ASSERT_EQUAL_INT(3, cap_count_op(UTLP_OP_ASSIGN));
    TEST_ASSERT_EQUAL_UINT8(1, r.devices[0].short_addr);
    TEST_ASSERT_EQUAL_UINT8(2, r.devices[1].short_addr);
    TEST_ASSERT_EQUAL_UINT8(3, r.devices[2].short_addr);
}

void test_pair_all_skips_already_enrolled(void)
{
    utlp_router_init(&r, 1);
    utlp_router_pair_device(&r, 0x100);   /* already has addr 1 */
    g_txn = 0;
    int n = utlp_router_pair_all(&r);
    TEST_ASSERT_EQUAL_INT(0, n);
    TEST_ASSERT_EQUAL_INT(0, cap_count_op(UTLP_OP_ASSIGN));
}

void test_auto_pair_assigns_on_advertisement(void)
{
    utlp_router_init(&r, 1);
    utlp_router_set_auto_pair(&r, true);
    utlp_router_enter_pair_mode(&r);

    utlp_frame_t f;
    utlp_router_on_rx(&r, &f, make_adv(&f, 0x555), -40, 90);

    TEST_ASSERT_EQUAL_UINT8(1, r.dev_count);
    TEST_ASSERT_EQUAL_UINT8(1, r.devices[0].short_addr); /* not 0xFF */
    TEST_ASSERT_EQUAL_INT(1, cap_count_op(UTLP_OP_ASSIGN));
}

void test_advertisement_ignored_when_not_pairing(void)
{
    utlp_router_init(&r, 1); /* operational, auto-pair off */
    utlp_frame_t f;
    utlp_router_on_rx(&r, &f, make_adv(&f, 0x777), -40, 90);
    TEST_ASSERT_EQUAL_UINT8(0, r.dev_count);
}

/* ---- unpair / groups / registry --------------------------------- */
void test_unpair_removes_and_compacts_registry(void)
{
    utlp_router_init(&r, 1);
    utlp_router_pair_device(&r, 0xA); /* addr 1 */
    utlp_router_pair_device(&r, 0xB); /* addr 2 */
    g_txn = 0;

    int rc = utlp_router_unpair(&r, 1);
    TEST_ASSERT_EQUAL_INT(0, rc);
    TEST_ASSERT_EQUAL_UINT8(1, r.dev_count);
    TEST_ASSERT_EQUAL_UINT8(2, r.devices[0].short_addr); /* B shifted down */
    TEST_ASSERT_EQUAL_UINT8(UTLP_OP_UNPAIR, hdr(cap_find_op(UTLP_OP_UNPAIR, 0))->opcode);
}

void test_unpair_unknown_address_returns_error(void)
{
    utlp_router_init(&r, 1);
    TEST_ASSERT_EQUAL_INT(-1, utlp_router_unpair(&r, 42));
}

/* ---- restore (NVS reload) --------------------------------------- */
void test_restore_device_adds_offline_row_without_tx(void)
{
    utlp_router_init(&r, 1);
    g_txn = 0;

    utlp_group_mask_t gm = { .bits = {0} };
    UTLP_GROUP_SET(gm, 5);
    int rc = utlp_router_restore_device(&r, 0xDEADBEEFu, 3, 7, &gm);

    TEST_ASSERT_EQUAL_INT(0, rc);
    TEST_ASSERT_EQUAL_UINT8(1, r.dev_count);
    TEST_ASSERT_EQUAL_HEX32(0xDEADBEEFu, r.devices[0].uuid.static_id);
    TEST_ASSERT_EQUAL_UINT8(3, r.devices[0].short_addr);
    TEST_ASSERT_EQUAL_UINT8(7, r.devices[0].dev_type);
    TEST_ASSERT_EQUAL_UINT(1, UTLP_IN_GROUP(r.devices[0].uuid.group_mask, 5));
    TEST_ASSERT_FALSE(r.devices[0].online);    /* offline until first poll */
    TEST_ASSERT_EQUAL_INT(0, g_txn);           /* no ASSIGN on restore */
}

void test_restore_device_rejects_duplicates_and_reserved_addrs(void)
{
    utlp_router_init(&r, 1);
    TEST_ASSERT_EQUAL_INT(0, utlp_router_restore_device(&r, 0xA, 1, 0, NULL));
    /* same static_id */
    TEST_ASSERT_EQUAL_INT(-1, utlp_router_restore_device(&r, 0xA, 2, 0, NULL));
    /* same short_addr */
    TEST_ASSERT_EQUAL_INT(-1, utlp_router_restore_device(&r, 0xB, 1, 0, NULL));
    /* reserved addresses */
    TEST_ASSERT_EQUAL_INT(-1, utlp_router_restore_device(&r, 0xC,
                                                         UTLP_ADDR_ROUTER, 0, NULL));
    TEST_ASSERT_EQUAL_INT(-1, utlp_router_restore_device(&r, 0xD,
                                                         UTLP_ADDR_BROADCAST, 0, NULL));
    TEST_ASSERT_EQUAL_UINT8(1, r.dev_count);
}

void test_set_groups_updates_mask_and_sends_unicast_assign(void)
{
    utlp_router_init(&r, 1);
    utlp_router_pair_device(&r, 0xA); /* addr 1 */
    g_txn = 0;

    utlp_group_mask_t gm = { .bits = {0} };
    UTLP_GROUP_SET(gm, 1);    /* groups 1 and 3 (old 0x000A) ... */
    UTLP_GROUP_SET(gm, 3);
    UTLP_GROUP_SET(gm, 240);  /* ... plus a group only the 256-bit map holds */
    int rc = utlp_router_set_groups(&r, 1, &gm);
    TEST_ASSERT_EQUAL_INT(0, rc);
    TEST_ASSERT_EQUAL_UINT(1, UTLP_IN_GROUP(r.devices[0].uuid.group_mask, 1));
    TEST_ASSERT_EQUAL_UINT(1, UTLP_IN_GROUP(r.devices[0].uuid.group_mask, 3));
    TEST_ASSERT_EQUAL_UINT(1, UTLP_IN_GROUP(r.devices[0].uuid.group_mask, 240));
    TEST_ASSERT_EQUAL_UINT(0, UTLP_IN_GROUP(r.devices[0].uuid.group_mask, 2));

    int i = cap_find_op(UTLP_OP_ASSIGN, 0);
    TEST_ASSERT_EQUAL_UINT(UTLP_AM_UNICAST, hdr(i)->fctrl.bits.addr_mode);
    TEST_ASSERT_EQUAL_UINT8(1, hdr(i)->dest);
    const utlp_assign_t *a = (const utlp_assign_t *)cap_payload(i);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(gm.bits, a->group_mask.bits, UTLP_GROUP_BYTES);
}

void test_registry_getters_and_find(void)
{
    utlp_router_init(&r, 1);
    utlp_router_pair_device(&r, 0xA); /* addr 1 */
    utlp_router_pair_device(&r, 0xB); /* addr 2 */

    TEST_ASSERT_EQUAL_UINT8(2, utlp_router_device_count(&r));
    TEST_ASSERT_NOT_NULL(utlp_router_get_device(&r, 0));
    TEST_ASSERT_NULL(utlp_router_get_device(&r, 9));
    TEST_ASSERT_NOT_NULL(utlp_router_find(&r, 2));
    TEST_ASSERT_NULL(utlp_router_find(&r, 99));
}

/* ---- uplink RX -------------------------------------------------- */
void test_status_response_updates_device_and_fires_event(void)
{
    utlp_router_init(&r, 1);
    utlp_router_pair_device(&r, 0xA); /* addr 1 */

    utlp_frame_t f;
    f.hdr.fctrl  = utlp_make_fctrl(UTLP_AM_UNICAST, false, true);
    f.hdr.dest   = UTLP_ADDR_ROUTER;
    f.hdr.src    = 1;
    f.hdr.seq    = 0;
    f.hdr.opcode = UTLP_OP_STATUS_RESP;
    utlp_status_t st = {0};
    st.temp_c = 33;
    memcpy(f.payload, &st, sizeof(st));

    int before = g_status;
    utlp_router_on_rx(&r, &f, UTLP_HDR_LEN + sizeof(st), -50, 88);

    TEST_ASSERT_EQUAL_INT(before + 1, g_status);
    TEST_ASSERT_EQUAL_UINT8(1, g_status_addr);
    TEST_ASSERT_EQUAL_INT8(-50, r.devices[0].last_rssi);
    TEST_ASSERT_TRUE(r.devices[0].online);
}

void test_reflected_downlink_opcode_is_ignored(void)
{
    utlp_router_init(&r, 1);
    utlp_router_pair_device(&r, 0xA);

    utlp_frame_t f;
    f.hdr.fctrl  = utlp_make_fctrl(UTLP_AM_BROADCAST, false, false);
    f.hdr.dest   = UTLP_ADDR_BROADCAST;
    f.hdr.src    = UTLP_ADDR_ROUTER;
    f.hdr.seq    = 0;
    f.hdr.opcode = UTLP_OP_BEACON; /* downlink op arriving on RX */

    int before = g_status;
    utlp_router_on_rx(&r, &f, UTLP_HDR_LEN, -50, 88);
    TEST_ASSERT_EQUAL_INT(before, g_status); /* no handling */
}

/* ---- poll scheduling & liveness --------------------------------- */
void test_tick_polls_devices_round_robin(void)
{
    utlp_router_init(&r, 1);
    utlp_router_pair_device(&r, 0xA); /* addr 1 */
    utlp_router_pair_device(&r, 0xB); /* addr 2 */

    g_txn = 0;
    utlp_router_tick(&r);
    int p1 = cap_find_op(UTLP_OP_POLL, 0);
    TEST_ASSERT_NOT_EQUAL(-1, p1);
    uint8_t first = hdr(p1)->dest;

    g_txn = 0;
    utlp_router_tick(&r);
    int p2 = cap_find_op(UTLP_OP_POLL, 0);
    uint8_t second = hdr(p2)->dest;

    TEST_ASSERT_NOT_EQUAL(first, second); /* different owner each frame */
}

void test_tick_marks_silent_device_lost(void)
{
    utlp_router_init(&r, 1);
    g_now = 0;
    utlp_router_pair_device(&r, 0xA); /* last_seen_tick = 0, online */
    TEST_ASSERT_TRUE(r.devices[0].online);

    g_now = 300000; /* well past UTLP_MISS_LIMIT * 25000 us */
    int before = g_lost;
    utlp_router_tick(&r);

    TEST_ASSERT_FALSE(r.devices[0].online);
    TEST_ASSERT_EQUAL_INT(before + 1, g_lost);
}
