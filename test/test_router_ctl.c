/**
 * test_router_ctl.c — host unit tests for the BLE control-link codec.
 *
 * router_ctl is the pure translation layer between the mobile app's
 * CMD/EVT/DEV byte payloads and utlp_router_* calls. Here the router is
 * fully *mocked* (mock_utlp_router), so every test asserts one of:
 *   - the exact router call a CMD byte string triggers (and its decoded args)
 *   - that a malformed/unknown CMD triggers *no* router call
 *   - the exact bytes an EVT or DEV snapshot encodes
 * No NimBLE and no hardware are involved.
 *
 * The router handle `r` is opaque to the codec — it only forwards the
 * pointer — so a single zeroed struct is reused for pointer identity.
 */
#include "unity.h"
#include "router_ctl.h"
#include "mock_utlp_router.h"

#include <string.h>

static utlp_router_t r;

/* Captured args from StubWithCallback, used for the array-bearing commands
 * (SET_GROUPS / EFFECT / DMX) where an exact byte compare is wanted. */
static int               g_calls;
static uint8_t           g_addr;
static utlp_group_mask_t g_mask;
static uint8_t           g_target;
static utlp_addr_mode_t  g_mode;
static utlp_effect_t     g_fx;
static uint32_t          g_delay;
static uint16_t          g_universe;
static uint8_t           g_dmx[64];
static uint16_t          g_dmxlen;

void setUp(void)
{
    g_calls = 0;
    memset(&g_mask, 0, sizeof(g_mask));
    memset(&g_fx, 0, sizeof(g_fx));
    memset(g_dmx, 0, sizeof(g_dmx));
}

void tearDown(void) {}

/* ================= CMD parse -> router action ===================== */

void test_arm_pair_enters_pair_mode(void)
{
    utlp_router_enter_pair_mode_Expect(&r);
    uint8_t cmd[] = { CTL_ARM_PAIR };
    router_ctl_on_cmd(&r, cmd, sizeof(cmd));
}

void test_disarm_pair_exits_pair_mode(void)
{
    utlp_router_exit_pair_mode_Expect(&r);
    uint8_t cmd[] = { CTL_DISARM_PAIR };
    router_ctl_on_cmd(&r, cmd, sizeof(cmd));
}

void test_pair_ok_pairs_decoded_static_id(void)
{
    uint32_t sid = 0xDEADBEEFu;
    utlp_router_pair_device_ExpectAndReturn(&r, sid, 1);
    uint8_t cmd[5] = { CTL_PAIR_OK };
    memcpy(&cmd[1], &sid, 4);   /* little-endian on the wire */
    router_ctl_on_cmd(&r, cmd, sizeof(cmd));
}

void test_pair_ok_too_short_is_ignored(void)
{
    /* Only 3 id bytes -> no router call (CMock fails on any unexpected call). */
    uint8_t cmd[4] = { CTL_PAIR_OK, 0x01, 0x02, 0x03 };
    router_ctl_on_cmd(&r, cmd, sizeof(cmd));
}

void test_unpair_forwards_addr(void)
{
    utlp_router_unpair_ExpectAndReturn(&r, 9, 0);
    uint8_t cmd[] = { CTL_UNPAIR, 9 };
    router_ctl_on_cmd(&r, cmd, sizeof(cmd));
}

static int set_groups_cb(utlp_router_t *rr, uint8_t addr,
                         const utlp_group_mask_t *mask, int call)
{
    (void)rr; (void)call;
    g_calls++;
    g_addr = addr;
    g_mask = *mask;
    return 0;
}

void test_set_groups_decodes_addr_and_mask(void)
{
    utlp_router_set_groups_StubWithCallback(set_groups_cb);

    uint8_t cmd[2 + UTLP_GROUP_BYTES] = { CTL_SET_GROUPS, 4 };
    for (uint8_t i = 0; i < UTLP_GROUP_BYTES; i++) {
        cmd[2 + i] = (uint8_t)(i + 1);
    }
    router_ctl_on_cmd(&r, cmd, sizeof(cmd));

    TEST_ASSERT_EQUAL_INT(1, g_calls);
    TEST_ASSERT_EQUAL_UINT8(4, g_addr);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(&cmd[2], g_mask.bits, UTLP_GROUP_BYTES);
}

void test_set_groups_short_mask_is_ignored(void)
{
    /* One byte short of a full 32-byte mask -> ignored, no call. */
    uint8_t cmd[2 + UTLP_GROUP_BYTES - 1] = { CTL_SET_GROUPS, 4 };
    router_ctl_on_cmd(&r, cmd, sizeof(cmd));
}

static int sched_effect_cb(utlp_router_t *rr, uint8_t target,
                           utlp_addr_mode_t mode, const utlp_effect_t *fx,
                           uint32_t delay, int call)
{
    (void)rr; (void)call;
    g_calls++;
    g_target = target;
    g_mode   = mode;
    g_fx     = *fx;
    g_delay  = delay;
    return 0;
}

void test_effect_decodes_mode_target_fx_and_lead(void)
{
    utlp_router_schedule_effect_StubWithCallback(sched_effect_cb);

    utlp_effect_t fx = {0};
    fx.effect_id  = 3;
    fx.speed      = 200;
    fx.intensity  = 128;
    fx.t_future   = 0x11223344u;
    fx.phase_seed = 0x55667788u;
    fx.params[0]  = 0xAB;
    fx.params[7]  = 0xCD;

    uint8_t cmd[3 + sizeof(utlp_effect_t)];
    cmd[0] = CTL_EFFECT;
    cmd[1] = UTLP_AM_GROUPCAST;   /* mode   */
    cmd[2] = 12;                  /* target */
    memcpy(&cmd[3], &fx, sizeof(fx));
    router_ctl_on_cmd(&r, cmd, sizeof(cmd));

    TEST_ASSERT_EQUAL_INT(1, g_calls);
    TEST_ASSERT_EQUAL_UINT8(12, g_target);
    TEST_ASSERT_EQUAL_INT(UTLP_AM_GROUPCAST, g_mode);
    TEST_ASSERT_EQUAL_UINT32(ROUTER_CTL_EFFECT_LEAD_TICKS, g_delay);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(&fx, &g_fx, sizeof(fx));
}

static int send_dmx_cb(utlp_router_t *rr, uint16_t universe,
                       const uint8_t *data, uint16_t len, int call)
{
    (void)rr; (void)call;
    g_calls++;
    g_universe = universe;
    g_dmxlen   = len;
    memcpy(g_dmx, data, len);
    return 0;
}

void test_dmx_decodes_universe_len_and_data(void)
{
    utlp_router_send_dmx_StubWithCallback(send_dmx_cb);

    uint8_t dmx[4] = { 10, 20, 30, 40 };
    uint16_t universe = 0x0102;
    uint8_t cmd[4 + sizeof(dmx)];
    cmd[0] = CTL_DMX;
    memcpy(&cmd[1], &universe, 2);
    cmd[3] = sizeof(dmx);
    memcpy(&cmd[4], dmx, sizeof(dmx));
    router_ctl_on_cmd(&r, cmd, sizeof(cmd));

    TEST_ASSERT_EQUAL_INT(1, g_calls);
    TEST_ASSERT_EQUAL_UINT16(0x0102, g_universe);
    TEST_ASSERT_EQUAL_UINT16(sizeof(dmx), g_dmxlen);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(dmx, g_dmx, sizeof(dmx));
}

void test_dmx_truncated_data_is_ignored(void)
{
    /* Declares 8 data bytes but only carries 2 -> ignored, no call. */
    uint8_t cmd[] = { CTL_DMX, 0x01, 0x00, 8, 0xAA, 0xBB };
    router_ctl_on_cmd(&r, cmd, sizeof(cmd));
}

void test_status_req_unicasts_status_request(void)
{
    utlp_router_unicast_ExpectAndReturn(&r, 7, UTLP_OP_STATUS_REQ,
                                        NULL, 0, true, 0);
    uint8_t cmd[] = { CTL_STATUS_REQ, 7 };
    router_ctl_on_cmd(&r, cmd, sizeof(cmd));
}

void test_pair_all_enrols_all(void)
{
    utlp_router_pair_all_ExpectAndReturn(&r, 5);
    uint8_t cmd[] = { CTL_PAIR_ALL };
    router_ctl_on_cmd(&r, cmd, sizeof(cmd));
}

void test_auto_pair_on(void)
{
    utlp_router_set_auto_pair_Expect(&r, true);
    uint8_t cmd[] = { CTL_AUTO_PAIR, 1 };
    router_ctl_on_cmd(&r, cmd, sizeof(cmd));
}

void test_auto_pair_off(void)
{
    utlp_router_set_auto_pair_Expect(&r, false);
    uint8_t cmd[] = { CTL_AUTO_PAIR, 0 };
    router_ctl_on_cmd(&r, cmd, sizeof(cmd));
}

void test_empty_command_is_ignored(void)
{
    uint8_t cmd[1] = { CTL_ARM_PAIR };
    router_ctl_on_cmd(&r, cmd, 0);   /* len 0 -> nothing happens */
}

void test_unknown_opcode_is_ignored(void)
{
    uint8_t cmd[] = { 0x7F, 0x01, 0x02 };
    router_ctl_on_cmd(&r, cmd, sizeof(cmd));
}

/* ===================== EVT encoders ============================== */

void test_enc_joined_layout(void)
{
    utlp_device_rec_t d = {0};
    d.uuid.static_id = 0x01020304u;
    d.short_addr     = 0x2A;
    d.last_rssi      = -60;

    uint8_t out[ROUTER_CTL_EVT_JOINED_LEN];
    uint16_t n = router_ctl_enc_joined(&d, out);

    TEST_ASSERT_EQUAL_UINT16(ROUTER_CTL_EVT_JOINED_LEN, n);
    uint8_t exp[ROUTER_CTL_EVT_JOINED_LEN] = {
        EVT_JOINED, 0x04, 0x03, 0x02, 0x01,   /* static_id, little-endian */
        0x2A, (uint8_t)-60,
    };
    TEST_ASSERT_EQUAL_UINT8_ARRAY(exp, out, n);
}

void test_enc_lost_layout(void)
{
    uint8_t out[ROUTER_CTL_EVT_LOST_LEN];
    uint16_t n = router_ctl_enc_lost(0x2A, out);

    TEST_ASSERT_EQUAL_UINT16(ROUTER_CTL_EVT_LOST_LEN, n);
    uint8_t exp[] = { EVT_LOST, 0x2A };
    TEST_ASSERT_EQUAL_UINT8_ARRAY(exp, out, n);
}

void test_enc_status_layout(void)
{
    utlp_status_t s = {0};
    s.rssi           = -50;
    s.lqi            = 88;
    s.temp_c         = 40;
    s.vbus_mv        = 4800;
    s.uptime_s       = 0x01020304u;
    s.fault_flags    = 0x00FF;
    s.clock_skew_ppm = -7;

    uint8_t out[ROUTER_CTL_EVT_STATUS_LEN];
    uint16_t n = router_ctl_enc_status(0x11, &s, out);

    TEST_ASSERT_EQUAL_UINT16(ROUTER_CTL_EVT_STATUS_LEN, n);
    TEST_ASSERT_EQUAL_UINT8(EVT_STATUS, out[0]);
    TEST_ASSERT_EQUAL_UINT8(0x11, out[1]);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(&s, &out[2], sizeof(s));
}

/* ===================== DEV snapshot ============================== */

void test_devsnap_encodes_count_and_records(void)
{
    utlp_device_rec_t d0 = {0};
    d0.uuid.static_id = 0xAABBCCDDu;
    d0.short_addr     = 1;
    d0.dev_type       = 7;
    d0.last_rssi      = -33;
    d0.online         = true;
    d0.uuid.group_mask.bits[0] = 0x0F;

    utlp_device_rec_t d1 = {0};
    d1.uuid.static_id = 0x11223344u;
    d1.short_addr     = 2;
    d1.dev_type       = 9;
    d1.last_rssi      = -77;
    d1.online         = false;
    d1.uuid.group_mask.bits[31] = 0x80;

    utlp_router_device_count_ExpectAndReturn(&r, 2);
    utlp_router_get_device_ExpectAndReturn(&r, 0, &d0);
    utlp_router_get_device_ExpectAndReturn(&r, 1, &d1);

    uint8_t out[256];
    uint16_t n = router_ctl_devsnap(&r, out, sizeof(out));

    const uint16_t REC = 4 + 1 + UTLP_GROUP_BYTES + 1 + 1 + 1;  /* 40 */
    TEST_ASSERT_EQUAL_UINT16(1 + 2 * REC, n);
    TEST_ASSERT_EQUAL_UINT8(2, out[0]);

    uint16_t p = 1;   /* record 0 */
    TEST_ASSERT_EQUAL_UINT8_ARRAY(&d0.uuid.static_id, &out[p], 4); p += 4;
    TEST_ASSERT_EQUAL_UINT8(1, out[p++]);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(d0.uuid.group_mask.bits, &out[p],
                                  UTLP_GROUP_BYTES); p += UTLP_GROUP_BYTES;
    TEST_ASSERT_EQUAL_UINT8(7, out[p++]);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)-33, out[p++]);
    TEST_ASSERT_EQUAL_UINT8(1, out[p++]);   /* online */

    /* record 1: skip to dev_type/rssi/online */
    TEST_ASSERT_EQUAL_UINT8_ARRAY(&d1.uuid.static_id, &out[p], 4); p += 4;
    TEST_ASSERT_EQUAL_UINT8(2, out[p++]);
    p += UTLP_GROUP_BYTES;
    TEST_ASSERT_EQUAL_UINT8(9, out[p++]);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)-77, out[p++]);
    TEST_ASSERT_EQUAL_UINT8(0, out[p++]);   /* offline */
}

void test_devsnap_truncates_when_buffer_too_small(void)
{
    utlp_device_rec_t d0 = {0};
    d0.short_addr = 1;

    /* count says 3, but the buffer has no room even for record 0 (needs 40
     * bytes past the count). Only the count byte is emitted. */
    utlp_router_device_count_ExpectAndReturn(&r, 3);
    utlp_router_get_device_ExpectAndReturn(&r, 0, &d0);

    uint8_t out[40];   /* < 1 + 40 */
    uint16_t n = router_ctl_devsnap(&r, out, sizeof(out));

    TEST_ASSERT_EQUAL_UINT16(1, n);
    TEST_ASSERT_EQUAL_UINT8(3, out[0]);   /* count is the real device count */
}

void test_devsnap_zero_max_writes_nothing(void)
{
    uint8_t out[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    uint16_t n = router_ctl_devsnap(&r, out, 0);
    TEST_ASSERT_EQUAL_UINT16(0, n);
}
