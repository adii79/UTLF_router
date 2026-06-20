/**
 * main.c — UTLP router application for the ESP32-S3.
 *
 *   CC1101 (UHF, half-duplex)  <--UTLP-->  STM32 light tubes
 *        |                                       ^
 *        |  utlp_router_*                        |
 *   [ router task @ 40 fps ] ---- beacons / downlink / poll
 *        |
 *   NimBLE GATT  <--control-->  mobile app
 *
 * One shared utlp_router_t is driven by the periodic superframe task and
 * mutated by BLE commands and CC1101 RX; a mutex serialises all access.
 */
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_mac.h"

#include "utlp_router.h"
#include "cc1101.h"
#include "router_ble.h"

static const char *TAG = "utlp_app";

#define SUPERFRAME_MS   25     /* 40 fps; sets max poll cadence */

static utlp_router_t    s_router;
static SemaphoreHandle_t s_lock;

#define LOCK()   xSemaphoreTakeRecursive(s_lock, portMAX_DELAY)
#define UNLOCK() xSemaphoreGiveRecursive(s_lock)

/* ---- BLE control opcodes (app <-> mobile) ----------------------- */
enum {
    CTL_ARM_PAIR    = 0x01,
    CTL_DISARM_PAIR = 0x02,
    CTL_PAIR_OK     = 0x03,  /* + u32 static_id                    */
    CTL_UNPAIR      = 0x04,  /* + u8 addr                          */
    CTL_SET_GROUPS  = 0x05,  /* + u8 addr, u16 mask                */
    CTL_EFFECT      = 0x06,  /* + u8 mode, u8 target, utlp_effect_t */
    CTL_DMX         = 0x07,  /* + u16 universe, u8 len, data[]     */
    CTL_STATUS_REQ  = 0x08,  /* + u8 addr                          */
    CTL_PAIR_ALL    = 0x09,  /* enrol all discovered tubes at once */
    CTL_AUTO_PAIR   = 0x0A,  /* + u8 enable (assign on sight)      */
};
enum {
    EVT_JOINED = 0x81,  /* u32 static_id, u8 addr, i8 rssi        */
    EVT_LOST   = 0x82,  /* u8 addr                                 */
    EVT_STATUS = 0x83,  /* u8 addr, utlp_status_t                  */
};

/* ------------------------------------------------------------------ */
/* CC1101 RX -> protocol core                                         */
/* ------------------------------------------------------------------ */
static void on_radio_rx(const uint8_t *data, uint8_t len,
                        int8_t rssi, uint8_t lqi)
{
    if (len > sizeof(utlp_frame_t)) {
        return;
    }
    utlp_frame_t f;
    memcpy(&f, data, len);
    LOCK();
    utlp_router_on_rx(&s_router, &f, len, rssi, lqi);
    UNLOCK();
}

/* ------------------------------------------------------------------ */
/* Router events -> BLE notifications (override the weak defaults)    */
/* ------------------------------------------------------------------ */
void utlp_evt_device_joined(const utlp_device_rec_t *d)
{
    uint8_t msg[7];
    msg[0] = EVT_JOINED;
    memcpy(&msg[1], &d->uuid.static_id, 4);
    msg[5] = d->short_addr;
    msg[6] = (uint8_t)d->last_rssi;
    router_ble_notify(msg, sizeof(msg));
    ESP_LOGI(TAG, "joined sid=%08x addr=%u rssi=%d",
             (unsigned)d->uuid.static_id, d->short_addr, d->last_rssi);
}

void utlp_evt_device_lost(const utlp_device_rec_t *d)
{
    uint8_t msg[2] = {EVT_LOST, d->short_addr};
    router_ble_notify(msg, sizeof(msg));
    ESP_LOGW(TAG, "lost addr=%u", d->short_addr);
}

void utlp_evt_status(uint8_t addr, const utlp_status_t *s)
{
    uint8_t msg[2 + sizeof(utlp_status_t)];
    msg[0] = EVT_STATUS;
    msg[1] = addr;
    memcpy(&msg[2], s, sizeof(*s));
    router_ble_notify(msg, sizeof(msg));
}

/* ------------------------------------------------------------------ */
/* BLE CMD -> router actions                                          */
/* ------------------------------------------------------------------ */
static void on_ble_cmd(const uint8_t *p, uint16_t len)
{
    if (len < 1) {
        return;
    }
    uint8_t op = p[0];
    const uint8_t *a = p + 1;
    uint16_t n = len - 1;

    LOCK();
    switch (op) {
    case CTL_ARM_PAIR:
        utlp_router_enter_pair_mode(&s_router);
        ESP_LOGI(TAG, "pair mode armed");
        break;
    case CTL_DISARM_PAIR:
        utlp_router_exit_pair_mode(&s_router);
        break;
    case CTL_PAIR_OK:
        if (n >= 4) {
            uint32_t sid;
            memcpy(&sid, a, 4);
            utlp_router_pair_device(&s_router, sid);
        }
        break;
    case CTL_UNPAIR:
        if (n >= 1) {
            utlp_router_unpair(&s_router, a[0]);
        }
        break;
    case CTL_SET_GROUPS:
        if (n >= 3) {
            uint16_t mask;
            memcpy(&mask, a + 1, 2);
            utlp_router_set_groups(&s_router, a[0], mask);
        }
        break;
    case CTL_EFFECT:
        if (n >= 2 + sizeof(utlp_effect_t)) {
            utlp_addr_mode_t mode = (utlp_addr_mode_t)a[0];
            uint8_t target = a[1];
            utlp_effect_t fx;
            memcpy(&fx, a + 2, sizeof(fx));
            /* render ~2 superframes out so every tube has the frame */
            utlp_router_schedule_effect(&s_router, target, mode, &fx,
                                        2 * SUPERFRAME_MS * 1000);
        }
        break;
    case CTL_DMX:
        if (n >= 3) {
            uint16_t universe;
            memcpy(&universe, a, 2);
            uint8_t dlen = a[2];
            if (n >= 3u + dlen) {
                utlp_router_send_dmx(&s_router, universe, a + 3, dlen);
            }
        }
        break;
    case CTL_STATUS_REQ:
        if (n >= 1) {
            utlp_router_unicast(&s_router, a[0], UTLP_OP_STATUS_REQ,
                                NULL, 0, true);
        }
        break;
    case CTL_PAIR_ALL: {
        int paired = utlp_router_pair_all(&s_router);
        ESP_LOGI(TAG, "pair-all enrolled %d tube(s)", paired);
        break;
    }
    case CTL_AUTO_PAIR:
        if (n >= 1) {
            utlp_router_set_auto_pair(&s_router, a[0] != 0);
            ESP_LOGI(TAG, "auto-pair %s", a[0] ? "on" : "off");
        }
        break;
    default:
        ESP_LOGW(TAG, "unknown ctl op 0x%02x", op);
        break;
    }
    UNLOCK();
}

/* ------------------------------------------------------------------ */
/* BLE DEV read -> registry snapshot                                  */
/* ------------------------------------------------------------------ */
static uint16_t on_ble_devsnap(uint8_t *out, uint16_t max)
{
    LOCK();
    uint16_t pos = 0;
    uint8_t count = utlp_router_device_count(&s_router);
    if (max < 1) { UNLOCK(); return 0; }
    out[pos++] = count;
    for (uint8_t i = 0; i < count; i++) {
        const utlp_device_rec_t *d = utlp_router_get_device(&s_router, i);
        if (!d || pos + 10 > max) {
            break;
        }
        memcpy(&out[pos], &d->uuid.static_id, 4); pos += 4;
        out[pos++] = d->short_addr;
        memcpy(&out[pos], &d->uuid.group_mask, 2); pos += 2;
        out[pos++] = d->dev_type;
        out[pos++] = (uint8_t)d->last_rssi;
        out[pos++] = d->online ? 1 : 0;
    }
    UNLOCK();
    return pos;
}

/* ------------------------------------------------------------------ */
/* Superframe heartbeat                                               */
/* ------------------------------------------------------------------ */
static void router_task(void *arg)
{
    (void)arg;
    TickType_t next = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(SUPERFRAME_MS);
    for (;;) {
        LOCK();
        utlp_router_tick(&s_router);
        UNLOCK();
        vTaskDelayUntil(&next, period);
    }
}

/* ------------------------------------------------------------------ */
/* app_main                                                           */
/* ------------------------------------------------------------------ */
void app_main(void)
{
    s_lock = xSemaphoreCreateRecursiveMutex();

    /* Derive a net seed from the factory MAC so each router is unique. */
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_BT);
    uint32_t net_seed = ((uint32_t)mac[2] << 24) | ((uint32_t)mac[3] << 16) |
                        ((uint32_t)mac[4] << 8) | mac[5];

    utlp_router_init(&s_router, net_seed);

    ESP_ERROR_CHECK(cc1101_init(on_radio_rx));
    if (!cc1101_present()) {
        ESP_LOGW(TAG, "CC1101 not detected — check wiring/SPI pins");
    }

    char name[24];
    snprintf(name, sizeof(name), "utlp-router-%02X%02X", mac[4], mac[5]);
    ESP_ERROR_CHECK(router_ble_init(name, on_ble_cmd, on_ble_devsnap));

    xTaskCreate(router_task, "utlp_sf", 4096, NULL, 10, NULL);

    ESP_LOGI(TAG, "router up: %s  seed=%08x", name, (unsigned)net_seed);
}
