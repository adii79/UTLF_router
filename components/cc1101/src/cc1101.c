/**
 * cc1101.c — CC1101 driver + UTLP PHY hooks for the ESP32-S3.
 *
 * Half-duplex: idle state is RX. utlp_phy_send() flips to TX for one
 * packet and the radio auto-returns to RX (MCSM1 TXOFF_MODE = RX).
 * GDO0 fires at end-of-packet; a dedicated task drains the RX FIFO and
 * forwards good frames to the registered callback.
 *
 * The register block below mirrors the STM32 tube's CC1101 radio config
 * (868 MHz / ~40 kBaud 2-FSK) so both ends of the UTLP link agree on the
 * over-air parameters. Only the role-specific state-machine register
 * (MCSM1) differs: the router idles in RX and auto-returns to RX after a
 * TX, whereas the slave drops to IDLE.
 */
#include "cc1101.h"

#include <string.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_rom_sys.h"

static const char *TAG = "cc1101";

/* ---- Strobe commands -------------------------------------------- */
#define CC1101_SRES     0x30
#define CC1101_SFSTXON  0x31
#define CC1101_SXOFF    0x32
#define CC1101_SCAL     0x33
#define CC1101_SRX      0x34
#define CC1101_STX      0x35
#define CC1101_SIDLE    0x36
#define CC1101_SFRX     0x3A
#define CC1101_SFTX     0x3B
#define CC1101_SNOP     0x3D

/* ---- Registers (subset) ----------------------------------------- */
#define CC1101_IOCFG0   0x02
#define CC1101_FIFOTHR  0x03
#define CC1101_PKTLEN   0x06
#define CC1101_PKTCTRL1 0x07
#define CC1101_PKTCTRL0 0x08
#define CC1101_CHANNR   0x0A
#define CC1101_MCSM1    0x17
#define CC1101_MCSM0    0x18

/* ---- Status registers (burst bit required) ---------------------- */
#define CC1101_PARTNUM     0x30
#define CC1101_VERSION     0x31
#define CC1101_RSSI        0x34
#define CC1101_MARCSTATE   0x35
#define CC1101_TXBYTES     0x3A
#define CC1101_RXBYTES     0x3B

/* ---- FIFO + access bits ----------------------------------------- */
#define CC1101_FIFO        0x3F
#define CC1101_WRITE_BURST 0x40
#define CC1101_READ_SINGLE 0x80
#define CC1101_READ_BURST  0xC0

#define MARCSTATE_RX       0x0D
#define RXBYTES_OVERFLOW   0x80

static spi_device_handle_t s_spi;
static cc1101_rx_cb_t       s_rx_cb;
static SemaphoreHandle_t    s_rx_sem;
static volatile bool        s_present;

/* 868 MHz / ~40 kBaud 2-FSK, variable length, CRC on, status appended.
 * Register values mirror the STM32 tube (see cc1101.c on the device). */
static const uint8_t s_cfg[][2] = {
    {CC1101_IOCFG0,   0x06}, /* GDO0: asserts on sync, deasserts EOP   */
    {CC1101_FIFOTHR,  0x47},
    {CC1101_PKTLEN,   CC1101_MAX_PACKET},
    {CC1101_PKTCTRL1, 0x04}, /* APPEND_STATUS=1, no hw addr check      */
    {CC1101_PKTCTRL0, 0x05}, /* variable length + CRC                  */
    {0x04, 0xD3},            /* SYNC1   (match tube)                    */
    {0x05, 0x91},            /* SYNC0   (match tube)                    */
    {CC1101_CHANNR,   0x00},
    {0x0B, 0x06},            /* FSCTRL1                                 */
    {0x0C, 0x00},            /* FSCTRL0                                 */
    {0x0D, 0x21},            /* FREQ2                                   */
    {0x0E, 0x65},            /* FREQ1                                   */
    {0x0F, 0x6A},            /* FREQ0  (~868 MHz)                       */
    {0x10, 0xCA},            /* MDMCFG4                                 */
    {0x11, 0x93},            /* MDMCFG3 (~40 kBaud; matches tube)       */
    {0x12, 0x03},            /* MDMCFG2 2-FSK, 30/32 sync (matches tube)*/
    {0x13, 0x22},            /* MDMCFG1                                 */
    {0x14, 0xF8},            /* MDMCFG0                                 */
    {0x15, 0x35},            /* DEVIATN                                 */
    {CC1101_MCSM1, 0x0F},    /* router role: RX after both RX and TX    */
    {CC1101_MCSM0, 0x18},    /* auto-cal IDLE->RX/TX, PO_TIMEOUT        */
    {0x19, 0x16},            /* FOCCFG                                  */
    {0x1A, 0x6C},            /* BSCFG                                   */
    {0x1B, 0x43},            /* AGCCTRL2                                */
    {0x1C, 0x40},            /* AGCCTRL1                                */
    {0x1D, 0x91},            /* AGCCTRL0                                */
    {0x21, 0x56},            /* FREND1                                  */
    {0x22, 0x10},            /* FREND0                                  */
    {0x23, 0xE9},            /* FSCAL3                                  */
    {0x24, 0x2A},            /* FSCAL2                                  */
    {0x25, 0x00},            /* FSCAL1                                  */
    {0x26, 0x1F},            /* FSCAL0                                  */
    {0x2C, 0x81},            /* TEST2                                   */
    {0x2D, 0x35},            /* TEST1                                   */
    {0x2E, 0x09},            /* TEST0                                   */
};

/* ------------------------------------------------------------------ */
/* SPI primitives — manual CS so we can wait for CHIP_RDYn (MISO low). */
/* ------------------------------------------------------------------ */
static inline void cs_low(void)
{
    gpio_set_level(CONFIG_CC1101_PIN_CS, 0);
    /* Wait for MISO to go low: the part is ready for a transaction.
     * Bounded so a mis-wired/muxed MISO can't deadlock the bus. */
    for (int i = 0; i < 200; i++) {
        if (!gpio_get_level(CONFIG_CC1101_PIN_MISO)) {
            break;
        }
        esp_rom_delay_us(1);
    }
}

static inline void cs_high(void)
{
    gpio_set_level(CONFIG_CC1101_PIN_CS, 1);
}

/* One full-duplex transfer over the bus (CS managed by caller). */
static void spi_xfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    spi_transaction_t t = {
        .length    = len * 8,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    spi_device_polling_transmit(s_spi, &t);
}

void cc1101_write_reg(uint8_t addr, uint8_t value)
{
    uint8_t tx[2] = {addr, value};
    cs_low();
    spi_xfer(tx, NULL, 2);
    cs_high();
}

static void write_burst(uint8_t addr, const uint8_t *data, uint8_t len)
{
    uint8_t tx[1 + CC1101_MAX_PACKET + 1];
    tx[0] = addr | CC1101_WRITE_BURST;
    memcpy(&tx[1], data, len);
    cs_low();
    spi_xfer(tx, NULL, len + 1);
    cs_high();
}

uint8_t cc1101_read_reg(uint8_t addr)
{
    /* Status registers (0x30..0x3D) need the burst bit to read value. */
    uint8_t access = (addr >= 0x30 && addr <= 0x3D)
                   ? CC1101_READ_BURST : CC1101_READ_SINGLE;
    uint8_t tx[2] = {(uint8_t)(addr | access), 0x00};
    uint8_t rx[2] = {0};
    cs_low();
    spi_xfer(tx, rx, 2);
    cs_high();
    return rx[1];
}

static void read_burst(uint8_t addr, uint8_t *data, uint8_t len)
{
    uint8_t tx[1 + CC1101_MAX_PACKET + 2];
    uint8_t rx[1 + CC1101_MAX_PACKET + 2];
    memset(tx, 0, len + 1);
    tx[0] = addr | CC1101_READ_BURST;
    cs_low();
    spi_xfer(tx, rx, len + 1);
    cs_high();
    memcpy(data, &rx[1], len);
}

void cc1101_strobe(uint8_t strobe)
{
    cs_low();
    spi_xfer(&strobe, NULL, 1);
    cs_high();
}

/* ------------------------------------------------------------------ */
/* GDO0 ISR — end-of-packet wakes the RX task.                        */
/* ------------------------------------------------------------------ */
static void IRAM_ATTR gdo0_isr(void *arg)
{
    (void)arg;
    BaseType_t hpw = pdFALSE;
    xSemaphoreGiveFromISR(s_rx_sem, &hpw);
    if (hpw) {
        portYIELD_FROM_ISR();
    }
}

static void enter_rx(void)
{
    cc1101_strobe(CC1101_SIDLE);
    cc1101_strobe(CC1101_SFRX);
    cc1101_strobe(CC1101_SRX);
}

static void rx_task(void *arg)
{
    (void)arg;
    for (;;) {
        if (xSemaphoreTake(s_rx_sem, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        uint8_t rxbytes = cc1101_read_reg(CC1101_RXBYTES);
        if (rxbytes & RXBYTES_OVERFLOW) {
            enter_rx();
            continue;
        }
        if ((rxbytes & 0x7F) == 0) {
            continue; /* spurious (e.g. our own TX toggled GDO0) */
        }
        uint8_t len = cc1101_read_reg(CC1101_FIFO); /* variable length */
        if (len == 0 || len > CC1101_MAX_PACKET) {
            enter_rx();
            continue;
        }
        uint8_t buf[CC1101_MAX_PACKET];
        uint8_t status[2]; /* RSSI, LQI|CRC_OK */
        read_burst(CC1101_FIFO, buf, len);
        read_burst(CC1101_FIFO, status, 2);

        bool crc_ok = (status[1] & 0x80) != 0;
        if (crc_ok && s_rx_cb) {
            int raw = status[0];
            int8_t rssi_dbm = (int8_t)((raw >= 128 ? raw - 256 : raw) / 2 - 74);
            uint8_t lqi = status[1] & 0x7F;
            s_rx_cb(buf, len, rssi_dbm, lqi);
        }
        /* MCSM1 keeps us in RX; re-arm only after overflow/error. */
    }
}

/* ------------------------------------------------------------------ */
/* Init                                                               */
/* ------------------------------------------------------------------ */
esp_err_t cc1101_init(cc1101_rx_cb_t rx_cb)
{
    s_rx_cb  = rx_cb;
    s_rx_sem = xSemaphoreCreateBinary();
    if (!s_rx_sem) {
        return ESP_ERR_NO_MEM;
    }

    /* CS as GPIO, idle high. */
    gpio_config_t cs = {
        .pin_bit_mask = 1ULL << CONFIG_CC1101_PIN_CS,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&cs);
    gpio_set_level(CONFIG_CC1101_PIN_CS, 1);

    spi_bus_config_t bus = {
        .mosi_io_num     = CONFIG_CC1101_PIN_MOSI,
        .miso_io_num     = CONFIG_CC1101_PIN_MISO,
        .sclk_io_num     = CONFIG_CC1101_PIN_SCLK,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = 64,
    };
    esp_err_t err = spi_bus_initialize(CONFIG_CC1101_SPI_HOST, &bus,
                                       SPI_DMA_CH_AUTO);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    spi_device_interface_config_t dev = {
        .clock_speed_hz = 5 * 1000 * 1000, /* CC1101 max ~6.5 MHz       */
        .mode           = 0,
        .spics_io_num   = -1,              /* manual CS                 */
        .queue_size     = 1,
    };
    err = spi_bus_add_device(CONFIG_CC1101_SPI_HOST, &dev, &s_spi);
    if (err != ESP_OK) {
        return err;
    }

    /* Reset sequence. */
    cs_high();
    esp_rom_delay_us(100);
    cc1101_strobe(CC1101_SRES);
    esp_rom_delay_us(100);

    for (size_t i = 0; i < sizeof(s_cfg) / sizeof(s_cfg[0]); i++) {
        cc1101_write_reg(s_cfg[i][0], s_cfg[i][1]);
    }

    uint8_t part = cc1101_read_reg(CC1101_PARTNUM);
    uint8_t ver  = cc1101_read_reg(CC1101_VERSION);
    s_present = (ver != 0x00 && ver != 0xFF);
    ESP_LOGI(TAG, "PARTNUM=0x%02x VERSION=0x%02x present=%d", part, ver, s_present);

    /* GDO0 interrupt on falling edge (end of packet). */
    gpio_config_t gdo = {
        .pin_bit_mask = 1ULL << CONFIG_CC1101_PIN_GDO0,
        .mode = GPIO_MODE_INPUT,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    gpio_config(&gdo);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(CONFIG_CC1101_PIN_GDO0, gdo0_isr, NULL);

    xTaskCreate(rx_task, "cc1101_rx", 4096, NULL, 12, NULL);

    enter_rx();
    return ESP_OK;
}

bool cc1101_present(void)
{
    return s_present;
}

/* ------------------------------------------------------------------ */
/* UTLP platform hooks                                                */
/* ------------------------------------------------------------------ */
int utlp_phy_send(const uint8_t *buf, uint8_t len)
{
    if (len == 0 || len > CC1101_MAX_PACKET) {
        return -1;
    }
    cc1101_strobe(CC1101_SIDLE);
    cc1101_strobe(CC1101_SFTX);

    uint8_t lenbyte = len;          /* variable-length: length first */
    write_burst(CC1101_FIFO, &lenbyte, 1);
    write_burst(CC1101_FIFO, buf, len);

    cc1101_strobe(CC1101_STX);

    /* Wait for TX to drain (radio auto-returns to RX via MCSM1). */
    for (int i = 0; i < 1000; i++) {
        uint8_t st = cc1101_read_reg(CC1101_MARCSTATE) & 0x1F;
        if (st == MARCSTATE_RX) {
            return 0;
        }
        esp_rom_delay_us(50);
    }
    enter_rx(); /* recover if it stalled */
    return -2;
}

void utlp_phy_set_channel(uint8_t ch)
{
    cc1101_write_reg(CC1101_CHANNR, ch);
}

uint32_t utlp_phy_timestamp(void)
{
    return (uint32_t)esp_timer_get_time(); /* microseconds, wraps ~71 min */
}
