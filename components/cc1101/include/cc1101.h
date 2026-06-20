/**
 * cc1101.h — CC1101 UHF transceiver driver for the ESP32-S3 (ESP-IDF).
 *
 * Provides the three UTLP platform hooks (utlp_phy_send / _set_channel /
 * _timestamp) plus init and an RX dispatch callback. Half-duplex: the
 * radio is in RX by default and flips to TX only for the duration of a
 * send, then returns to RX.
 *
 * Wiring is configured through menuconfig (Component config -> CC1101)
 * or by overriding the CONFIG_CC1101_* defaults below.
 */
#ifndef CC1101_H
#define CC1101_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/* ---- Default pin map (override in menuconfig / sdkconfig) -------- */
#ifndef CONFIG_CC1101_PIN_SCLK
#define CONFIG_CC1101_PIN_SCLK   12
#endif
#ifndef CONFIG_CC1101_PIN_MISO
#define CONFIG_CC1101_PIN_MISO   13
#endif
#ifndef CONFIG_CC1101_PIN_MOSI
#define CONFIG_CC1101_PIN_MOSI   11
#endif
#ifndef CONFIG_CC1101_PIN_CS
#define CONFIG_CC1101_PIN_CS     10
#endif
#ifndef CONFIG_CC1101_PIN_GDO0
#define CONFIG_CC1101_PIN_GDO0   9
#endif
#ifndef CONFIG_CC1101_SPI_HOST
#define CONFIG_CC1101_SPI_HOST   1   /* SPI2_HOST */
#endif

/* Max UTLP frame the driver will move through the 64-byte FIFO. */
#define CC1101_MAX_PACKET   61

/* RX callback: invoked from the radio task with a freshly received
 * frame (UTLP bytes, no length/CRC), plus link metrics. */
typedef void (*cc1101_rx_cb_t)(const uint8_t *data, uint8_t len,
                               int8_t rssi_dbm, uint8_t lqi);

/* Bring up SPI, reset and configure the radio, start the RX task. */
esp_err_t cc1101_init(cc1101_rx_cb_t rx_cb);

/* True once the part number / version register reads back sane. */
bool cc1101_present(void);

/* Low-level register access (exposed for tuning / diagnostics). */
void    cc1101_write_reg(uint8_t addr, uint8_t value);
uint8_t cc1101_read_reg(uint8_t addr);
void    cc1101_strobe(uint8_t strobe);

#endif /* CC1101_H */
