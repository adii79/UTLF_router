/**
 * router_btn.c — debounced single-button gesture detector. See header.
 */
#include "router_btn.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "router_btn";

#define BTN_GPIO        CONFIG_ROUTER_BTN_GPIO
#define POLL_MS         20
#define PRESSED_LEVEL   (CONFIG_ROUTER_BTN_ACTIVE_LOW ? 0 : 1)

static router_btn_cb_t s_on_short;
static router_btn_cb_t s_on_long;

static void btn_task(void *arg)
{
    (void)arg;
    bool     was_down  = false;
    uint32_t held_ms   = 0;
    bool     long_fired = false;

    for (;;) {
        bool down = gpio_get_level(BTN_GPIO) == PRESSED_LEVEL;

        if (down && !was_down) {
            held_ms    = 0;          /* press started */
            long_fired = false;
        } else if (down) {
            held_ms += POLL_MS;
            if (!long_fired && held_ms >= (uint32_t)CONFIG_ROUTER_BTN_LONG_MS) {
                long_fired = true;   /* fire once, while still held */
                ESP_LOGW(TAG, "long hold (%lu ms)", (unsigned long)held_ms);
                if (s_on_long) {
                    s_on_long();
                }
            }
        } else if (!down && was_down) {
            /* released: a short press only counts if it wasn't a long hold
             * and cleared the debounce floor. */
            if (!long_fired && held_ms >= (uint32_t)CONFIG_ROUTER_BTN_DEBOUNCE_MS) {
                ESP_LOGI(TAG, "short press (%lu ms)", (unsigned long)held_ms);
                if (s_on_short) {
                    s_on_short();
                }
            }
        }

        was_down = down;
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
    }
}

esp_err_t router_btn_init(router_btn_cb_t on_short, router_btn_cb_t on_long)
{
    s_on_short = on_short;
    s_on_long  = on_long;

    gpio_config_t io = {
        .pin_bit_mask = 1ULL << BTN_GPIO,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = CONFIG_ROUTER_BTN_ACTIVE_LOW ? GPIO_PULLUP_ENABLE
                                                     : GPIO_PULLUP_DISABLE,
        .pull_down_en = CONFIG_ROUTER_BTN_ACTIVE_LOW ? GPIO_PULLDOWN_DISABLE
                                                     : GPIO_PULLDOWN_ENABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&io);
    if (err != ESP_OK) {
        return err;
    }

    if (xTaskCreate(btn_task, "router_btn", 3072, NULL, 5, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "button on GPIO%d (active %s, long=%dms)",
             BTN_GPIO, CONFIG_ROUTER_BTN_ACTIVE_LOW ? "low" : "high",
             CONFIG_ROUTER_BTN_LONG_MS);
    return ESP_OK;
}
