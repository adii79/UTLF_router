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
#include "esp_sleep.h"
#include "esp_system.h"

#include "utlp_router.h"
#include "utlp_events.h"
#include "cc1101.h"
#include "router_ble.h"
#include "router_ctl.h"
#include "router_store.h"
#include "router_btn.h"

static const char *TAG = "utlp_app";

#define SUPERFRAME_MS   25     /* 40 fps; sets max poll cadence */

/* Firmware version surfaced in the INFO characteristic. */
#define ROUTER_FW_MAJOR 1
#define ROUTER_FW_MINOR 0

static utlp_router_t     s_router;
static SemaphoreHandle_t s_lock;

/* Stable identity, captured once in app_main and served over INFO. */
static uint8_t  s_mac[6];
static uint32_t s_router_id;    /* == net_seed; unique per board */
static char     s_name[24];

#define LOCK()   xSemaphoreTakeRecursive(s_lock, portMAX_DELAY)
#define UNLOCK() xSemaphoreGiveRecursive(s_lock)

/* The BLE control opcodes and CMD/EVT/DEV byte layouts live in router_ctl.h;
 * this file only owns the BLE transport wiring and the router lock. */
/* CC1101 RX -> protocol core                                         */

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
    uint8_t msg[ROUTER_CTL_EVT_JOINED_LEN];
    router_ble_notify(msg, router_ctl_enc_joined(d, msg));
    ESP_LOGI(TAG, "joined sid=%08x addr=%u rssi=%d",
             (unsigned)d->uuid.static_id, d->short_addr, d->last_rssi);
    /* Auto-pair enrols devices from the RX path (no CMD), so persist here.
     * App-driven pairing already re-saves via on_ble_cmd's dirty flag. */
    if (s_router.auto_pair && !UTLP_REC_DISCOVERED(d)) {
        router_store_save(&s_router);
    }
}

void utlp_evt_device_lost(const utlp_device_rec_t *d)
{
    uint8_t msg[ROUTER_CTL_EVT_LOST_LEN];
    router_ble_notify(msg, router_ctl_enc_lost(d->short_addr, msg));
    ESP_LOGW(TAG, "lost addr=%u", d->short_addr);
}

void utlp_evt_status(uint8_t addr, const utlp_status_t *s)
{
    uint8_t msg[ROUTER_CTL_EVT_STATUS_LEN];
    router_ble_notify(msg, router_ctl_enc_status(addr, s, msg));
}

/* ------------------------------------------------------------------ */
/* BLE CMD -> router actions                                          */
/* ------------------------------------------------------------------ */
static void on_ble_cmd(const uint8_t *p, uint16_t len)
{
    LOCK();
    if (router_ctl_on_cmd(&s_router, p, len)) {
        router_store_save(&s_router);   /* pairing/grouping changed */
    }
    UNLOCK();
}

/* ------------------------------------------------------------------ */
/* BLE INFO read -> stable router identity                            */
/* Layout (LE): mac[6] router_id:u32 fw_major:u8 fw_minor:u8          */
/*              name_len:u8 name[name_len]                            */
/* ------------------------------------------------------------------ */
static uint16_t on_ble_info(uint8_t *out, uint16_t max)
{
    uint8_t nlen = (uint8_t)strlen(s_name);
    uint16_t need = 6 + 4 + 1 + 1 + 1 + nlen;
    if (max < need) {
        return 0;
    }
    uint16_t pos = 0;
    memcpy(&out[pos], s_mac, 6);              pos += 6;
    memcpy(&out[pos], &s_router_id, 4);       pos += 4;
    out[pos++] = ROUTER_FW_MAJOR;
    out[pos++] = ROUTER_FW_MINOR;
    out[pos++] = nlen;
    memcpy(&out[pos], s_name, nlen);          pos += nlen;
    return pos;
}

/* ------------------------------------------------------------------ */
/* Button gestures (single GPIO, see router_btn)                      */
/* ------------------------------------------------------------------ */
/* Short hold -> power off: deep-sleep and arm the same button as the  */
/* wake source. Fired on release, so the pin is idle before we sleep.  */
static void on_btn_short(void)
{
    ESP_LOGI(TAG, "power: entering deep sleep (press button to wake)");
    uint64_t mask = 1ULL << CONFIG_ROUTER_BTN_GPIO;
#if CONFIG_ROUTER_BTN_ACTIVE_LOW
    esp_sleep_enable_ext1_wakeup(mask, ESP_EXT1_WAKEUP_ANY_LOW);
#else
    esp_sleep_enable_ext1_wakeup(mask, ESP_EXT1_WAKEUP_ANY_HIGH);
#endif
    esp_deep_sleep_start();
}

/* Long hold -> factory reset: wipe persisted pairings and reboot so the */
/* registry comes back empty (the default, un-paired state).             */
static void on_btn_long(void)
{
    ESP_LOGW(TAG, "factory reset: erasing pairings and rebooting");
    router_store_erase();
    esp_restart();
}

/* ------------------------------------------------------------------ */
/* BLE DEV read -> registry snapshot                                  */
/* ------------------------------------------------------------------ */
static uint16_t on_ble_devsnap(uint8_t *out, uint16_t max)
{
    LOCK();
    uint16_t n = router_ctl_devsnap(&s_router, out, max);
    UNLOCK();
    return n;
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

    /* The factory BT MAC is the router's unique hardcoded id; derive the
     * net seed (and the app-facing router_id) from it so each board is
     * distinct on both the radio and the BLE control link. */
    esp_read_mac(s_mac, ESP_MAC_BT);
    s_router_id = ((uint32_t)s_mac[2] << 24) | ((uint32_t)s_mac[3] << 16) |
                  ((uint32_t)s_mac[4] << 8) | s_mac[5];

    utlp_router_init(&s_router, s_router_id);

    ESP_ERROR_CHECK(cc1101_init(on_radio_rx));
    if (!cc1101_present()) {
        ESP_LOGW(TAG, "CC1101 not detected — check wiring/SPI pins");
    }

    snprintf(s_name, sizeof(s_name), "utlp-router-%02X%02X", s_mac[4], s_mac[5]);
    /* router_ble_init brings up NVS; restore persisted pairings after it. */
    ESP_ERROR_CHECK(router_ble_init(s_name, on_ble_cmd, on_ble_devsnap,
                                    on_ble_info));

    LOCK();
    router_store_load(&s_router);
    UNLOCK();

    ESP_ERROR_CHECK(router_btn_init(on_btn_short, on_btn_long));

    xTaskCreate(router_task, "utlp_sf", 4096, NULL, 10, NULL);

    ESP_LOGI(TAG, "router up: %s  id=%08x  fw=%d.%d", s_name,
             (unsigned)s_router_id, ROUTER_FW_MAJOR, ROUTER_FW_MINOR);
}
