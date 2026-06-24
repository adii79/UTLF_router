/**
 * router_store.h — NVS persistence for the router's device registry.
 *
 * Pairings live in RAM (utlp_router_t) at runtime; without this layer they
 * would be lost on every reboot or deep-sleep power cycle. router_store
 * mirrors the enrolled rows (static_id, short_addr, dev_type, groups) plus
 * the auto-pair flag into an NVS blob so the router comes back to the same
 * fleet after a restart, and a long-press factory reset can wipe them.
 *
 * The caller serialises access (router lock) exactly as for utlp_router_*.
 * NVS must already be initialised (router_ble_init does this) before load.
 */
#ifndef ROUTER_STORE_H
#define ROUTER_STORE_H

#include "esp_err.h"
#include "utlp_router.h"

/* Repopulate the registry from NVS on boot. Restored devices come back
 * offline (utlp_router_restore_device) and re-lock off beacons. Missing
 * or first-boot storage is not an error (the registry is left empty). */
esp_err_t router_store_load(utlp_router_t *r);

/* Persist the currently enrolled rows + auto-pair flag. Call after any
 * pairing/grouping change (router_ctl_on_cmd returned dirty, or a device
 * auto-paired). Discovered-but-unenrolled rows are not saved. */
esp_err_t router_store_save(const utlp_router_t *r);

/* Factory reset: erase all persisted pairings. The caller typically
 * reboots afterwards so the registry comes up empty. */
esp_err_t router_store_erase(void);

#endif /* ROUTER_STORE_H */
