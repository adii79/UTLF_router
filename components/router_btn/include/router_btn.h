/**
 * router_btn.h — single multi-function push button.
 *
 * One GPIO, two gestures, distinguished purely by how long it is held:
 *
 *   short hold  — pressed and released before ROUTER_BTN_LONG_MS
 *                 -> on_short()  (the app uses this to power-toggle:
 *                    enter deep sleep / wake on the next press)
 *   long hold   — held for ROUTER_BTN_LONG_MS or more
 *                 -> on_long()   (the app uses this for factory reset)
 *
 * on_long() fires once, the moment the threshold is crossed (while still
 * held), and suppresses the short gesture for that press. on_short() fires
 * on release, so the button is already up — safe to arm a wake source and
 * sleep without an immediate spurious wake.
 *
 * The pin, active level and timings are set in Kconfig ("Router button").
 * Callbacks run on the button's own task; keep them short or hand off.
 */
#ifndef ROUTER_BTN_H
#define ROUTER_BTN_H

#include "esp_err.h"

typedef void (*router_btn_cb_t)(void);

/* Configure the button GPIO and start the detection task. Either callback
 * may be NULL. Returns ESP_OK once the task is running. */
esp_err_t router_btn_init(router_btn_cb_t on_short, router_btn_cb_t on_long);

#endif /* ROUTER_BTN_H */
