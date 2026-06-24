/**
 * utlp_protocol.h — UHF Tube Lighting Protocol, shared definitions.
 *
 * Link layer for Pixiq-RF: ESP32 router (master) <-> STM32 device (slave)
 * over a half-duplex CC1101 UHF transceiver. Shared by both ends.
 *
 * All multi-byte fields are little-endian on the wire.
 */
#ifndef UTLP_PROTOCOL_H
#define UTLP_PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>

/* ------------------------------------------------------------------ */
/* Constants                                                          */
/* ------------------------------------------------------------------ */
#define UTLP_VERSION          0x01u
#define UTLP_HDR_LEN          5u      /* fctrl+dest+src+seq+opcode      */
#define UTLP_MAX_PAYLOAD      58u     /* 64B FIFO - hdr - crc headroom  */
#define UTLP_MAX_FRAME        (UTLP_HDR_LEN + UTLP_MAX_PAYLOAD)

#define UTLP_ADDR_ROUTER      0x00u   /* reserved: the master           */
#define UTLP_ADDR_BROADCAST   0xFFu   /* reserved: everyone             */
#define UTLP_GROUP_BYTES      32u     /* 256-bit membership bitmap       */
#define UTLP_MAX_GROUPS       255u    /* group ids 0..254; 0xFF=bcast    */
#define UTLP_PAIR_CHANNEL     0u      /* fixed well-known pair channel   */
#define UTLP_MISS_LIMIT       8u      /* beacons missed -> lost sync     */

/* ------------------------------------------------------------------ */
/* Address modes (FCTRL bits [1:0])                                   */
/* ------------------------------------------------------------------ */
typedef enum {
    UTLP_AM_UNICAST   = 0,  /* dest = short address           */
    UTLP_AM_GROUPCAST = 1,  /* dest = group id (0..254)       */
    UTLP_AM_BROADCAST = 2,  /* dest = 0xFF                    */
    UTLP_AM_RESERVED  = 3
} utlp_addr_mode_t;

/* ------------------------------------------------------------------ */
/* Opcodes                                                            */
/* ------------------------------------------------------------------ */
typedef enum {
    /* downlink: router -> device  (0x00..0x7F) */
    UTLP_OP_BEACON      = 0x01,
    UTLP_OP_PAIR_REQ    = 0x02,
    UTLP_OP_ASSIGN      = 0x03,
    UTLP_OP_UNPAIR      = 0x04,
    UTLP_OP_STATUS_REQ  = 0x05,
    UTLP_OP_POLL        = 0x06,
    UTLP_OP_CMD         = 0x10,
    UTLP_OP_EFFECT      = 0x11,
    UTLP_OP_DMX         = 0x12,
    UTLP_OP_DATA        = 0x13,
    /* uplink: device -> router    (0x80..0xFF) */
    UTLP_OP_ADV         = 0x80,
    UTLP_OP_PAIR_ACK    = 0x81,
    UTLP_OP_ASSIGN_ACK  = 0x82,
    UTLP_OP_STATUS_RESP = 0x83,
    UTLP_OP_ACK         = 0x84,
    UTLP_OP_NACK        = 0x85,
    UTLP_OP_ID_RESP     = 0x86
} utlp_opcode_t;

#define UTLP_OP_IS_UPLINK(op)   (((op) & 0x80u) != 0u)

/* ------------------------------------------------------------------ */
/* Frame control byte                                                 */
/* ------------------------------------------------------------------ */
typedef union {
    uint8_t raw;
    struct {
        uint8_t addr_mode : 2;  /* utlp_addr_mode_t                */
        uint8_t ack_req   : 1;  /* device must ACK when polled     */
        uint8_t direction : 1;  /* 0 downlink, 1 uplink            */
        uint8_t version   : 2;  /* UTLP_VERSION                    */
        uint8_t flags     : 2;  /* reserved                        */
    } bits;
} utlp_fctrl_t;

/* ------------------------------------------------------------------ */
/* MAC header + frame view                                            */
/* ------------------------------------------------------------------ */
typedef struct __attribute__((packed)) {
    utlp_fctrl_t fctrl;
    uint8_t      dest;    /* short addr | group id | 0xFF      */
    uint8_t      src;     /* sender short addr (router = 0x00) */
    uint8_t      seq;     /* rolling, for dedup + ack match    */
    uint8_t      opcode;  /* utlp_opcode_t                     */
} utlp_hdr_t;

typedef struct __attribute__((packed)) {
    utlp_hdr_t hdr;
    uint8_t    payload[UTLP_MAX_PAYLOAD];
} utlp_frame_t;

/* ------------------------------------------------------------------ */
/* Group membership: 256-bit bitmap, group g => byte g/8, bit g%8.    */
/* byte 0 holds groups 0..7 (little-endian bit order within a byte),  */
/* a superset of the former 16-bit layout.                            */
/* ------------------------------------------------------------------ */
typedef struct __attribute__((packed)) {
    uint8_t bits[UTLP_GROUP_BYTES];
} utlp_group_mask_t;

#define UTLP_IN_GROUP(mask, g) \
    (((mask).bits[((g) >> 3) & 0x1Fu] >> ((g) & 0x7u)) & 0x1u)
#define UTLP_GROUP_SET(mask, g) \
    ((mask).bits[((g) >> 3) & 0x1Fu] |= (uint8_t)(1u << ((g) & 0x7u)))
#define UTLP_GROUP_CLR(mask, g) \
    ((mask).bits[((g) >> 3) & 0x1Fu] &= (uint8_t)~(1u << ((g) & 0x7u)))

/* ------------------------------------------------------------------ */
/* Identity: 32-bit factory serial + group membership bitmap          */
/* ------------------------------------------------------------------ */
typedef struct __attribute__((packed)) {
    uint32_t          static_id;    /* factory-burned serial         */
    utlp_group_mask_t group_mask;   /* membership bitmap             */
} utlp_uuid_t;

/* ------------------------------------------------------------------ */
/* Payload structs (all packed, little-endian)                        */
/* ------------------------------------------------------------------ */

/* 0x80 ADV */
typedef struct __attribute__((packed)) {
    uint32_t static_id;
    uint8_t  dev_type;
    uint8_t  fw_major;
    uint8_t  fw_minor;
    uint8_t  caps;        /* capability flags                  */
    uint16_t pixel_count;
} utlp_adv_t;

/* 0x03 ASSIGN */
typedef struct __attribute__((packed)) {
    uint32_t          static_id;   /* target (echoed for confirmation)  */
    uint8_t           short_addr;  /* assigned runtime address          */
    utlp_group_mask_t group_mask;  /* assigned groups (256-bit bitmap)  */
    uint32_t          net_seed;    /* seeds hop sequence + effect PRNGs */
} utlp_assign_t;

/* 0x01 BEACON */
typedef struct __attribute__((packed)) {
    uint32_t t_now;       /* router tick at TX                 */
    uint16_t sf_id;       /* superframe counter                */
    uint16_t hop_index;   /* current channel index             */
    uint8_t  slot_owner;  /* uplink grant; 0xFF = none         */
    uint8_t  flags;
} utlp_beacon_t;

/* 0x11 EFFECT (scheduled, synced) */
typedef struct __attribute__((packed)) {
    uint8_t  effect_id;
    uint8_t  speed;
    uint8_t  intensity;
    uint8_t  flags;
    uint32_t t_future;    /* router tick at which to render    */
    uint32_t phase_seed;  /* shared seed for cross-tube phase  */
    uint8_t  params[8];
} utlp_effect_t;

/* 0x12 DMX slice */
typedef struct __attribute__((packed)) {
    uint16_t universe;
    uint16_t offset;      /* first channel index in this slice */
    uint8_t  len;         /* channels in data[]                */
    uint8_t  data[48];
} utlp_dmx_t;

/* 0x83 STATUS_RESP */
typedef struct __attribute__((packed)) {
    int8_t   rssi;
    uint8_t  lqi;
    uint8_t  temp_c;
    uint16_t vbus_mv;
    uint32_t uptime_s;
    uint16_t fault_flags;
    int16_t  clock_skew_ppm;
} utlp_status_t;

/* ------------------------------------------------------------------ */
/* Small helpers for building headers                                 */
/* ------------------------------------------------------------------ */
static inline utlp_fctrl_t utlp_make_fctrl(utlp_addr_mode_t am,
                                           bool ack_req, bool uplink)
{
    utlp_fctrl_t f;
    f.raw = 0;
    f.bits.addr_mode = (uint8_t)am;
    f.bits.ack_req   = ack_req ? 1u : 0u;
    f.bits.direction = uplink ? 1u : 0u;
    f.bits.version   = UTLP_VERSION;
    return f;
}

#endif /* UTLP_PROTOCOL_H */
