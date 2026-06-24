/**
 * test_utlp_protocol.c — wire-format invariants for utlp_protocol.h.
 *
 * These guard the on-the-wire layout the STM32 slaves also depend on:
 * if a struct grows or a field shifts, the radio link silently breaks,
 * so the packed sizes are asserted explicitly.
 */
#include "unity.h"
#include "utlp_protocol.h"

void setUp(void) {}
void tearDown(void) {}

void test_header_is_five_packed_bytes(void)
{
    TEST_ASSERT_EQUAL_UINT(5, UTLP_HDR_LEN);
    TEST_ASSERT_EQUAL_UINT(5, sizeof(utlp_hdr_t));
    TEST_ASSERT_EQUAL_UINT(1, sizeof(utlp_fctrl_t));
}

void test_frame_size_is_header_plus_payload(void)
{
    TEST_ASSERT_EQUAL_UINT(UTLP_HDR_LEN + UTLP_MAX_PAYLOAD,
                           sizeof(utlp_frame_t));
}

void test_payload_structs_are_packed(void)
{
    TEST_ASSERT_EQUAL_UINT(10, sizeof(utlp_adv_t));    /* 4+1+1+1+1+2 */
    TEST_ASSERT_EQUAL_UINT(41, sizeof(utlp_assign_t)); /* 4+1+32+4    */
    TEST_ASSERT_EQUAL_UINT(10, sizeof(utlp_beacon_t)); /* 4+2+2+1+1   */
    TEST_ASSERT_EQUAL_UINT(20, sizeof(utlp_effect_t)); /* 1*4+4+4+8   */
    TEST_ASSERT_EQUAL_UINT(36, sizeof(utlp_uuid_t));   /* 4+32        */
    TEST_ASSERT_EQUAL_UINT(32, sizeof(utlp_group_mask_t));
    TEST_ASSERT_TRUE(sizeof(utlp_assign_t) <= UTLP_MAX_PAYLOAD);
}

void test_make_fctrl_packs_bits(void)
{
    utlp_fctrl_t f = utlp_make_fctrl(UTLP_AM_GROUPCAST, true, true);
    TEST_ASSERT_EQUAL_UINT(UTLP_AM_GROUPCAST, f.bits.addr_mode);
    TEST_ASSERT_EQUAL_UINT(1, f.bits.ack_req);
    TEST_ASSERT_EQUAL_UINT(1, f.bits.direction);
    TEST_ASSERT_EQUAL_UINT(UTLP_VERSION, f.bits.version);

    utlp_fctrl_t d = utlp_make_fctrl(UTLP_AM_UNICAST, false, false);
    TEST_ASSERT_EQUAL_UINT(0, d.bits.ack_req);
    TEST_ASSERT_EQUAL_UINT(0, d.bits.direction);
}

void test_op_is_uplink_macro(void)
{
    TEST_ASSERT_TRUE(UTLP_OP_IS_UPLINK(UTLP_OP_ADV));
    TEST_ASSERT_TRUE(UTLP_OP_IS_UPLINK(UTLP_OP_STATUS_RESP));
    TEST_ASSERT_FALSE(UTLP_OP_IS_UPLINK(UTLP_OP_BEACON));
    TEST_ASSERT_FALSE(UTLP_OP_IS_UPLINK(UTLP_OP_EFFECT));
}

void test_in_group_macro(void)
{
    utlp_group_mask_t mask = { .bits = {0} };
    UTLP_GROUP_SET(mask, 1);   /* groups 1 and 3 ... */
    UTLP_GROUP_SET(mask, 3);
    UTLP_GROUP_SET(mask, 200);  /* ... and a high group only the 256-bit map can hold */
    TEST_ASSERT_EQUAL_UINT(0, UTLP_IN_GROUP(mask, 0));
    TEST_ASSERT_EQUAL_UINT(1, UTLP_IN_GROUP(mask, 1));
    TEST_ASSERT_EQUAL_UINT(0, UTLP_IN_GROUP(mask, 2));
    TEST_ASSERT_EQUAL_UINT(1, UTLP_IN_GROUP(mask, 3));
    TEST_ASSERT_EQUAL_UINT(1, UTLP_IN_GROUP(mask, 200));
    TEST_ASSERT_EQUAL_UINT(0, UTLP_IN_GROUP(mask, 199));
    UTLP_GROUP_CLR(mask, 3);
    TEST_ASSERT_EQUAL_UINT(0, UTLP_IN_GROUP(mask, 3));
}
