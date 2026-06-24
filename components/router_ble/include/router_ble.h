/**
 * router_ble.h — BLE (NimBLE) control link: router <-> mobile app.
 *
 * Exposes one GATT service with four characteristics:
 *   CMD  (write)   app -> router commands (arm pairing, effects, groups…)
 *   EVT  (notify)  router -> app events   (device joined/lost, status…)
 *   DEV  (read)    app reads a snapshot of the device registry
 *   INFO (read)    app reads the router's stable identity (MAC, id, fw…)
 *
 * The wire format of CMD/EVT/DEV payloads is owned by the app layer
 * (see router_ctl.* in main); this module only moves bytes.
 */
#ifndef ROUTER_BLE_H
#define ROUTER_BLE_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/* Called (from the NimBLE host task) when the app writes the CMD char. */
typedef void (*router_ble_cmd_cb_t)(const uint8_t *data, uint16_t len);

/* Called when the app reads the DEV char; fill out (<= max) and return
 * the number of bytes written. */
typedef uint16_t (*router_ble_devsnap_cb_t)(uint8_t *out, uint16_t max);

/* Called when the app reads the INFO char; fill out (<= max) with the
 * router's stable identity and return the number of bytes written. */
typedef uint16_t (*router_ble_info_cb_t)(uint8_t *out, uint16_t max);

/* Bring up the controller + NimBLE host, register the service and start
 * advertising under `name`. info_cb may be NULL. */
esp_err_t router_ble_init(const char *name,
                          router_ble_cmd_cb_t cmd_cb,
                          router_ble_devsnap_cb_t dev_cb,
                          router_ble_info_cb_t info_cb);

/* Push an event notification to the subscribed central. Returns 0 on
 * success, <0 if no central is connected/subscribed. */
int  router_ble_notify(const uint8_t *data, uint16_t len);

bool router_ble_connected(void);

#endif /* ROUTER_BLE_H */
