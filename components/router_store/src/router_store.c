/**
 * router_store.c — NVS persistence for the device registry. See header.
 *
 * One blob ("reg") in the "utlp_reg" namespace holds a small header plus
 * one fixed-size row per enrolled device:
 *
 *   [ver:u8][auto_pair:u8][count:u8]
 *   count x [static_id:u32][short_addr:u8][dev_type:u8][group_mask:32]
 *
 * All access runs under the router lock (saves are serialised), so the
 * scratch buffer below is a file-static rather than a large stack frame.
 */
#include "router_store.h"

#include <string.h>
#include "nvs.h"
#include "esp_log.h"

static const char *TAG = "router_store";

#define STORE_NS    "utlp_reg"
#define STORE_KEY   "reg"
#define STORE_VER   1u

#define HDR_LEN     3u                              /* ver, auto_pair, count   */
#define ROW_LEN     (4u + 1u + 1u + UTLP_GROUP_BYTES)
#define BLOB_MAX    (HDR_LEN + UTLP_MAX_DEVICES * ROW_LEN)

static uint8_t s_buf[BLOB_MAX];

esp_err_t router_store_save(const utlp_router_t *r)
{
    uint8_t count = utlp_router_device_count(r);
    uint16_t pos = HDR_LEN;

    for (uint8_t i = 0; i < count; i++) {
        const utlp_device_rec_t *d = utlp_router_get_device(r, i);
        if (!d || UTLP_REC_DISCOVERED(d)) {
            continue; /* skip rows that were heard but never enrolled */
        }
        memcpy(&s_buf[pos], &d->uuid.static_id, 4); pos += 4;
        s_buf[pos++] = d->short_addr;
        s_buf[pos++] = d->dev_type;
        memcpy(&s_buf[pos], d->uuid.group_mask.bits, UTLP_GROUP_BYTES);
        pos += UTLP_GROUP_BYTES;
    }

    s_buf[0] = (uint8_t)STORE_VER;
    s_buf[1] = r->auto_pair ? 1u : 0u;
    s_buf[2] = (uint8_t)((pos - HDR_LEN) / ROW_LEN);

    nvs_handle_t h;
    esp_err_t err = nvs_open(STORE_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_open failed: %s", esp_err_to_name(err));
        return err;
    }
    err = nvs_set_blob(h, STORE_KEY, s_buf, pos);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "saved %u device(s)", s_buf[2]);
    } else {
        ESP_LOGW(TAG, "save failed: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t router_store_load(utlp_router_t *r)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(STORE_NS, NVS_READONLY, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK; /* first boot — nothing stored yet */
    }
    if (err != ESP_OK) {
        return err;
    }

    size_t len = sizeof(s_buf);
    err = nvs_get_blob(h, STORE_KEY, s_buf, &len);
    nvs_close(h);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK;
    }
    if (err != ESP_OK) {
        return err;
    }
    if (len < HDR_LEN || s_buf[0] != STORE_VER) {
        ESP_LOGW(TAG, "ignoring stored blob (ver/size mismatch)");
        return ESP_OK;
    }

    uint8_t count = s_buf[2];
    uint16_t pos = HDR_LEN;
    uint8_t restored = 0;
    for (uint8_t i = 0; i < count && pos + ROW_LEN <= len; i++) {
        uint32_t static_id;
        memcpy(&static_id, &s_buf[pos], 4); pos += 4;
        uint8_t short_addr = s_buf[pos++];
        uint8_t dev_type   = s_buf[pos++];
        utlp_group_mask_t gm;
        memcpy(gm.bits, &s_buf[pos], UTLP_GROUP_BYTES);
        pos += UTLP_GROUP_BYTES;

        if (utlp_router_restore_device(r, static_id, short_addr,
                                       dev_type, &gm) == 0) {
            restored++;
        }
    }
    utlp_router_set_auto_pair(r, s_buf[1] != 0);
    ESP_LOGI(TAG, "restored %u device(s), auto_pair=%u", restored, s_buf[1]);
    return ESP_OK;
}

esp_err_t router_store_erase(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(STORE_NS, NVS_READWRITE, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK;
    }
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_erase_all(h);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    ESP_LOGW(TAG, "pairings erased: %s", esp_err_to_name(err));
    return err;
}
