/**
 * router_ble.c — NimBLE peripheral implementing the router control link.
 */
#include "router_ble.h"

#include <string.h>
#include "esp_log.h"
#include "nvs_flash.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *TAG = "router_ble";

/* ---- 128-bit UUIDs (LE byte order for BLE_UUID128_INIT) ----------
 * Service A1B2C3D4-1000-4000-8000-0000000000xx                      */
#define UTLP_UUID_TAIL(last) \
    0x##last, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, \
    0x00, 0x40, 0x00, 0x10, 0xD4, 0xC3, 0xB2, 0xA1

static const ble_uuid128_t k_svc_uuid  = BLE_UUID128_INIT(UTLP_UUID_TAIL(01));
static const ble_uuid128_t k_cmd_uuid  = BLE_UUID128_INIT(UTLP_UUID_TAIL(02));
static const ble_uuid128_t k_evt_uuid  = BLE_UUID128_INIT(UTLP_UUID_TAIL(03));
static const ble_uuid128_t k_dev_uuid  = BLE_UUID128_INIT(UTLP_UUID_TAIL(04));
static const ble_uuid128_t k_info_uuid = BLE_UUID128_INIT(UTLP_UUID_TAIL(05));

static router_ble_cmd_cb_t     s_cmd_cb;
static router_ble_devsnap_cb_t s_dev_cb;
static router_ble_info_cb_t    s_info_cb;
static char                    s_name[32];

static uint8_t  s_own_addr_type;
static uint16_t s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_evt_val_handle;
static bool     s_subscribed;

static void start_advertising(void);

/* ------------------------------------------------------------------ */
/* GATT access                                                        */
/* ------------------------------------------------------------------ */
static int gatt_access(uint16_t conn, uint16_t attr,
                       struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn; (void)attr; (void)arg;

    if (ble_uuid_cmp(ctxt->chr->uuid, &k_cmd_uuid.u) == 0) {
        if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
            uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
            uint8_t buf[256];
            if (len > sizeof(buf)) {
                return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            }
            uint16_t out_len = 0;
            ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &out_len);
            if (s_cmd_cb) {
                s_cmd_cb(buf, out_len);
            }
            return 0;
        }
    } else if (ble_uuid_cmp(ctxt->chr->uuid, &k_dev_uuid.u) == 0) {
        if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
            uint8_t buf[512];
            uint16_t n = s_dev_cb ? s_dev_cb(buf, sizeof(buf)) : 0;
            int rc = os_mbuf_append(ctxt->om, buf, n);
            return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
    } else if (ble_uuid_cmp(ctxt->chr->uuid, &k_info_uuid.u) == 0) {
        if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
            uint8_t buf[64];
            uint16_t n = s_info_cb ? s_info_cb(buf, sizeof(buf)) : 0;
            int rc = os_mbuf_append(ctxt->om, buf, n);
            return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
    }
    return BLE_ATT_ERR_UNLIKELY;
}

static const struct ble_gatt_chr_def k_chrs[] = {
    {
        .uuid      = &k_cmd_uuid.u,
        .access_cb = gatt_access,
        .flags     = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
    },
    {
        .uuid        = &k_evt_uuid.u,
        .access_cb   = gatt_access,
        .flags       = BLE_GATT_CHR_F_NOTIFY,
        .val_handle  = &s_evt_val_handle,
    },
    {
        .uuid      = &k_dev_uuid.u,
        .access_cb = gatt_access,
        .flags     = BLE_GATT_CHR_F_READ,
    },
    {
        .uuid      = &k_info_uuid.u,
        .access_cb = gatt_access,
        .flags     = BLE_GATT_CHR_F_READ,
    },
    {0},
};

static const struct ble_gatt_svc_def k_svcs[] = {
    {
        .type            = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid            = &k_svc_uuid.u,
        .characteristics = k_chrs,
    },
    {0},
};

/* ------------------------------------------------------------------ */
/* GAP                                                                */
/* ------------------------------------------------------------------ */
static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            s_conn_handle = event->connect.conn_handle;
            ESP_LOGI(TAG, "central connected");
        } else {
            start_advertising();
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "central disconnected");
        s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        s_subscribed  = false;
        start_advertising();
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == s_evt_val_handle) {
            s_subscribed = event->subscribe.cur_notify;
        }
        break;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        start_advertising();
        break;
    default:
        break;
    }
    return 0;
}

static void start_advertising(void)
{
    struct ble_hs_adv_fields fields = {0};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name = (uint8_t *)s_name;
    fields.name_len = strlen(s_name);
    fields.name_is_complete = 1;
    fields.uuids128 = (ble_uuid128_t *)&k_svc_uuid;
    fields.num_uuids128 = 1;
    fields.uuids128_is_complete = 1;
    ble_gap_adv_set_fields(&fields);

    struct ble_gap_adv_params adv = {
        .conn_mode = BLE_GAP_CONN_MODE_UND,
        .disc_mode = BLE_GAP_DISC_MODE_GEN,
    };
    int rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER,
                               &adv, gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv start failed: %d", rc);
    }
}

/* ------------------------------------------------------------------ */
/* Host lifecycle                                                     */
/* ------------------------------------------------------------------ */
static void on_sync(void)
{
    ble_hs_util_ensure_addr(0);
    ble_hs_id_infer_auto(0, &s_own_addr_type);
    start_advertising();
}

static void on_reset(int reason)
{
    ESP_LOGW(TAG, "nimble reset; reason=%d", reason);
}

static void host_task(void *param)
{
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

esp_err_t router_ble_init(const char *name,
                          router_ble_cmd_cb_t cmd_cb,
                          router_ble_devsnap_cb_t dev_cb,
                          router_ble_info_cb_t info_cb)
{
    s_cmd_cb  = cmd_cb;
    s_dev_cb  = dev_cb;
    s_info_cb = info_cb;
    strncpy(s_name, name ? name : "utlp-router", sizeof(s_name) - 1);

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        return err;
    }

    err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init failed: %d", err);
        return err;
    }

    ble_hs_cfg.sync_cb  = on_sync;
    ble_hs_cfg.reset_cb = on_reset;

    ble_svc_gap_init();
    ble_svc_gatt_init();

    int rc = ble_gatts_count_cfg(k_svcs);
    if (rc != 0) {
        return ESP_FAIL;
    }
    rc = ble_gatts_add_svcs(k_svcs);
    if (rc != 0) {
        return ESP_FAIL;
    }

    ble_svc_gap_device_name_set(s_name);
    nimble_port_freertos_init(host_task);
    return ESP_OK;
}

int router_ble_notify(const uint8_t *data, uint16_t len)
{
    if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE || !s_subscribed) {
        return -1;
    }
    struct os_mbuf *om = ble_hs_mbuf_from_flat(data, len);
    if (!om) {
        return -2;
    }
    int rc = ble_gatts_notify_custom(s_conn_handle, s_evt_val_handle, om);
    return rc == 0 ? 0 : -3;
}

bool router_ble_connected(void)
{
    return s_conn_handle != BLE_HS_CONN_HANDLE_NONE;
}
