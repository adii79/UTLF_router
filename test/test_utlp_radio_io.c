/**
 * test_utlp_radio_io.c — explicit CMock mocking of the radio I/O.
 *
 * This file demonstrates the two directions of the half-duplex link:
 *
 *   TRANSMIT  the core calls utlp_phy_send() -> mocked with CMock's
 *             ExpectWithArray so we assert the *exact* bytes the router
 *             puts on the air (header + payload), not just that it sent.
 *
 *   RECEIVE   on a real board the CC1101 GDO0 ISR calls utlp_router_on_rx()
 *             with a freshly received frame. In the test, the mocked PHY
 *             plays that role: phy_receives() injects a frame exactly as
 *             the driver would, and we assert how the router reacts.
 *
 * The round-trip test wires both together: verify the polled request that
 * goes out, then deliver the device's reply coming back in.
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
    /* Clock + events use stubs; utlp_phy_send is deliberately NOT stubbed
     * here — every test sets its own CMock Expect on the transmit. */
    utlp_phy_timestamp_StubWithCallback(phy_now_cb);
    utlp_phy_set_channel_Ignore();
    utlp_evt_device_joined_StubWithCallback(evt_joined_cb);
    utlp_evt_device_lost_StubWithCallback(evt_lost_cb);
    utlp_evt_status_StubWithCallback(evt_status_cb);
}

void tearDown(void) {}

/* Build the exact on-wire bytes of a frame, mirroring the router's
 * internal tx_frame(), so we can hand it to ExpectWithArray. */
static uint8_t build_frame(uint8_t *out, utlp_addr_mode_t am, uint8_t dest,
                           uint8_t src, uint8_t seq, uint8_t op,
                           bool ack, bool uplink,
                           const void *payload, uint8_t plen)
{
    utlp_hdr_t *h = (utlp_hdr_t *)out;
    h->fctrl  = utlp_make_fctrl(am, ack, uplink);
    h->dest   = dest;
    h->src    = src;
    h->seq    = seq;
    h->opcode = op;
    if (plen && payload) {
        memcpy(out + UTLP_HDR_LEN, payload, plen);
    }
    return (uint8_t)(UTLP_HDR_LEN + plen);
}

/* The mocked PHY delivering a frame off the air (what the GDO0 ISR does). */
static void phy_receives(utlp_frame_t *f, uint8_t len, int8_t rssi, uint8_t lqi)
{
    utlp_router_on_rx(&r, f, len, rssi, lqi);
}

/* ---- TRANSMIT: verify exact bytes via CMock ExpectWithArray ----- */

void test_unicast_transmits_exact_frame(void)
{
    utlp_router_init(&r, 1);

    uint8_t pl[3] = {0xDE, 0xAD, 0xBE};
    uint8_t exp[UTLP_MAX_FRAME];
    uint8_t n = build_frame(exp, UTLP_AM_UNICAST, 5, UTLP_ADDR_ROUTER, 0,
                            UTLP_OP_CMD, /*ack=*/true, /*uplink=*/false,
                            pl, sizeof(pl));

    /* CMock: expect this precise buffer (n bytes) and length, return 0. */
    utlp_phy_send_ExpectWithArrayAndReturn(exp, n, n, 0);

    utlp_router_unicast(&r, 5, UTLP_OP_CMD, pl, sizeof(pl), true);
    /* CMock verifies the call + bytes at tearDown; a mismatch fails here. */
}

void test_broadcast_transmits_exact_frame(void)
{
    utlp_router_init(&r, 1);

    uint8_t exp[UTLP_MAX_FRAME];
    uint8_t n = build_frame(exp, UTLP_AM_BROADCAST, UTLP_ADDR_BROADCAST,
                            UTLP_ADDR_ROUTER, 0, UTLP_OP_CMD,
                            /*ack=*/false, /*uplink=*/false, NULL, 0);

    utlp_phy_send_ExpectWithArrayAndReturn(exp, n, n, 0);

    utlp_router_broadcast(&r, UTLP_OP_CMD, NULL, 0);
}

void test_scheduled_effect_transmits_byte_exact_frame(void)
{
    uint32_t seed = 0x11110000u;
    utlp_router_init(&r, seed);
    g_now = 1000;

    utlp_effect_t fx = {0};
    fx.effect_id = 3;
    fx.speed     = 200;

    /* What the router should stamp: future tick + derived phase seed. */
    utlp_effect_t exp_fx = fx;
    exp_fx.t_future   = 1500;          /* g_now + delay */
    exp_fx.phase_seed = seed ^ 1500u;  /* defaulted because fx.phase_seed==0 */

    uint8_t exp[UTLP_MAX_FRAME];
    uint8_t n = build_frame(exp, UTLP_AM_BROADCAST, UTLP_ADDR_BROADCAST,
                            UTLP_ADDR_ROUTER, 0, UTLP_OP_EFFECT,
                            /*ack=*/false, /*uplink=*/false,
                            &exp_fx, sizeof(exp_fx));

    utlp_phy_send_ExpectWithArrayAndReturn(exp, n, n, 0);

    utlp_router_schedule_effect(&r, 0, UTLP_AM_BROADCAST, &fx, 500);
}

/* ---- RECEIVE -> TRANSMIT: an advert in drives an ASSIGN out ----- */

void test_received_advert_drives_assign_transmit(void)
{
    uint32_t seed = 0xCAFE0001u;
    uint32_t sid  = 0xABCDEF01u;
    utlp_router_init(&r, seed);
    utlp_router_set_auto_pair(&r, true);
    utlp_router_enter_pair_mode(&r);

    /* Expect the ASSIGN the router will emit in response to the advert. */
    utlp_assign_t a = { .static_id = sid, .short_addr = 1,
                        .group_mask = { .bits = {0} }, .net_seed = seed };
    uint8_t exp[UTLP_MAX_FRAME];
    uint8_t n = build_frame(exp, UTLP_AM_BROADCAST, UTLP_ADDR_BROADCAST,
                            UTLP_ADDR_ROUTER, 0, UTLP_OP_ASSIGN,
                            /*ack=*/true, /*uplink=*/false, &a, sizeof(a));
    utlp_phy_send_ExpectWithArrayAndReturn(exp, n, n, 0);

    /* RECEIVE: the device advertises. */
    utlp_frame_t adv;
    adv.hdr.fctrl  = utlp_make_fctrl(UTLP_AM_UNICAST, false, true);
    adv.hdr.dest   = UTLP_ADDR_ROUTER;
    adv.hdr.src    = UTLP_ADDR_BROADCAST;
    adv.hdr.seq    = 0;
    adv.hdr.opcode = UTLP_OP_ADV;
    utlp_adv_t body = { .static_id = sid, .dev_type = 7, .fw_major = 1,
                        .fw_minor = 0, .caps = 0, .pixel_count = 60 };
    memcpy(adv.payload, &body, sizeof(body));

    phy_receives(&adv, (uint8_t)(UTLP_HDR_LEN + sizeof(body)), -40, 95);

    TEST_ASSERT_EQUAL_UINT8(1, r.devices[0].short_addr);
}

/* ---- Full round trip: poll out, status back in ------------------ */

void test_poll_request_then_status_response_roundtrip(void)
{
    utlp_router_init(&r, 1);

    /* Pre-enrol a device at addr 7 without going through the radio. */
    r.dev_count = 1;
    memset(&r.devices[0], 0, sizeof(r.devices[0]));
    r.devices[0].short_addr   = 7;
    r.devices[0].uuid.static_id = 0x0000ABCDu;
    r.devices[0].online       = false;

    /* TRANSMIT (mocked + asserted): ask device 7 for its status. */
    uint8_t exp[UTLP_MAX_FRAME];
    uint8_t n = build_frame(exp, UTLP_AM_UNICAST, 7, UTLP_ADDR_ROUTER, 0,
                            UTLP_OP_STATUS_REQ, /*ack=*/true, /*uplink=*/false,
                            NULL, 0);
    utlp_phy_send_ExpectWithArrayAndReturn(exp, n, n, 0);
    utlp_router_unicast(&r, 7, UTLP_OP_STATUS_REQ, NULL, 0, true);

    /* RECEIVE (injected): device 7 replies with a status report. */
    utlp_frame_t resp;
    resp.hdr.fctrl  = utlp_make_fctrl(UTLP_AM_UNICAST, false, true);
    resp.hdr.dest   = UTLP_ADDR_ROUTER;
    resp.hdr.src    = 7;
    resp.hdr.seq    = 0;
    resp.hdr.opcode = UTLP_OP_STATUS_RESP;
    utlp_status_t st = {0};
    st.temp_c         = 41;
    st.clock_skew_ppm = -12;
    memcpy(resp.payload, &st, sizeof(st));

    phy_receives(&resp, (uint8_t)(UTLP_HDR_LEN + sizeof(st)), -55, 77);

    /* The reply must update the device record and fire the status event. */
    TEST_ASSERT_EQUAL_INT(1, g_status);
    TEST_ASSERT_EQUAL_UINT8(7, g_status_addr);
    TEST_ASSERT_TRUE(r.devices[0].online);
    TEST_ASSERT_EQUAL_INT8(-55, r.devices[0].last_rssi);
}
