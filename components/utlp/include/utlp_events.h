/**
 * utlp_events.h — UTLP router -> application event callbacks.
 *
 * Defined as weak no-ops in utlp_router.c so the core links standalone;
 * override on target (the BLE layer forwards them to the mobile app) or
 * mock them in host unit tests.
 *
 * Include this header *after* the types are available (it pulls in
 * utlp_router.h itself); utlp_router.h must not include it back.
 */
#ifndef UTLP_EVENTS_H
#define UTLP_EVENTS_H

#include "utlp_router.h"

/* A device was discovered or (re)assigned an address. */
void utlp_evt_device_joined(const utlp_device_rec_t *d);

/* A device missed its liveness window and was marked offline. */
void utlp_evt_device_lost(const utlp_device_rec_t *d);

/* A polled device returned a status report. */
void utlp_evt_status(uint8_t addr, const utlp_status_t *s);

#endif /* UTLP_EVENTS_H */
