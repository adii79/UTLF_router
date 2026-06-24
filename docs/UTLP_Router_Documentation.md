---
title: "UTLP Router — ESP32-S3 Firmware"
subtitle: "Detailed File Structure, Working Flow, and API Reference"
date: "2026-06-24"
---

# 1. Overview

A master node for the **UHF Tube Lighting Protocol (UTLP)**. An ESP32-S3 owns a
half-duplex **CC1101 UHF** link down to STM32 light tubes, and exposes a **BLE
(NimBLE)** control link up to a mobile app.

```
   mobile app  --BLE/GATT-->  ESP32-S3 router  --CC1101 UHF-->  STM32 tubes
                              (this firmware)     (half-duplex)
```

The router is the sole scheduler of the radio medium: it beacons, pushes
downlink (commands / DMX / synced effects), and polls one device at a time for
uplink — so two slaves never collide.

---

# 2. File structure

```
utlf_router/
|-- CMakeLists.txt                  project-level (ESP-IDF)
|-- main/
|   |-- CMakeLists.txt
|   `-- main.c                      app entry: wiring, superframe task, glue
|-- components/
|   |-- utlp/                       * portable protocol core (no ESP coupling)
|   |   |-- include/
|   |   |   |-- utlp_protocol.h     wire format: frames, opcodes, payloads
|   |   |   |-- utlp_router.h       master API + device registry
|   |   |   |-- utlp_device.h       slave contract (REFERENCE only, not compiled)
|   |   |   |-- utlp_events.h       router->app event callbacks (weak)
|   |   |   `-- utlp_phy.h          3 platform hooks the core calls
|   |   `-- src/
|   |       `-- utlp_router.c       state machine + scheduler
|   |-- cc1101/                     UHF radio driver (SPI) + PHY hooks impl
|   |   |-- include/cc1101.h
|   |   |-- src/cc1101.c
|   |   `-- Kconfig.projbuild        pin map menuconfig
|   |-- router_ble/                 NimBLE peripheral (CMD/EVT/DEV/INFO GATT)
|   |   |-- include/router_ble.h
|   |   `-- src/router_ble.c
|   |-- router_ctl/                 BLE byte-codec <-> utlp_router_* (host-testable)
|   |   |-- include/router_ctl.h
|   |   `-- src/router_ctl.c
|   |-- router_store/               NVS persistence of pairings
|   |   |-- include/router_store.h
|   |   `-- src/router_store.c
|   `-- router_btn/                 single multi-gesture push button
|       |-- include/router_btn.h
|       |-- src/router_btn.c
|       `-- Kconfig
`-- test/                           host unit tests (Ceedling/Unity/CMock)
    |-- test_utlp_protocol.c
    |-- test_utlp_router.c
    |-- test_router_ctl.c
    |-- test_utlp_radio_io.c
    `-- support/utlp_test_harness.{c,h}
```

## 2.1 Layering (top = app, bottom = portable)

```
            main.c  -- app glue, locking, identity, button actions
   +-----------+---------------+---------------+
router_ble  router_ctl     router_store    router_btn
 (transport) (byte codec)   (NVS blob)      (gestures)
   +-----------+-------+-------+---------------+
                  utlp_router  (state machine + scheduler)   <- portable
                       |  calls
                  utlp_phy_*   (3 hooks)
                       |  implemented by
                    cc1101  (SPI + GDO0 RX)
```

The `utlp/` core has **zero** ESP dependencies — it talks to hardware only
through three `utlp_phy_*` hooks and emits app events through three weak
`utlp_evt_*` callbacks. That is what makes it host-unit-testable.

---

# 3. Boot & runtime flow

## 3.1 `app_main()` startup (main/main.c)

1. Create recursive mutex `s_lock` (serialises all router access).
2. Read factory BT MAC -> derive `s_router_id` (= `net_seed`, unique per board).
3. `utlp_router_init(&s_router, s_router_id)` — registry empty, state `OPERATIONAL`.
4. `cc1101_init(on_radio_rx)` — SPI up, radio configured, RX task started; warn if not detected.
5. `router_ble_init(name, on_ble_cmd, on_ble_devsnap, on_ble_info)` — brings up
   **NVS**, NimBLE host, GATT service, starts advertising as `utlp-router-XXXX`.
6. `router_store_load(&s_router)` — repopulate registry from NVS (runs *after* BLE inits NVS).
7. `router_btn_init(on_btn_short, on_btn_long)` — button task.
8. `xTaskCreate(router_task, ...)` — the 40 fps superframe heartbeat.

## 3.2 Three concurrent execution contexts, one shared state

| Context        | Trigger                  | What it does                                            | Lock          |
|----------------|--------------------------|---------------------------------------------------------|---------------|
| `router_task`  | every 25 ms              | `utlp_router_tick()` -> beacon + one poll + hop         | LOCK/UNLOCK   |
| `cc1101_rx`    | GDO0 IRQ (end-of-packet) | drain FIFO -> `on_radio_rx` -> `utlp_router_on_rx()`    | LOCK/UNLOCK   |
| NimBLE host    | app GATT write/read      | `on_ble_cmd` -> `router_ctl_on_cmd()`                   | LOCK/UNLOCK   |

All three mutate the single `s_router`; the recursive mutex prevents races.

## 3.3 Superframe (one 25 ms tick, utlp_router_tick)

```
tick: t = timestamp(); sf_id++
  set_channel(hop_channel)        <- deterministic LCG, both ends agree
  emit_beacon()                   <- broadcast time + slot owner
  poll ONE device (round-robin)   <- UTLP_OP_POLL, ack_req
  liveness check on that device   <- miss > 8 beacons -> mark offline, evt_lost
```

Downlink (effects / DMX / commands) is injected **between** ticks by the BLE
command path, not inside the tick.

---

# 4. Wire protocol (`utlp_protocol.h`)

## 4.1 Frame layout (little-endian on the wire)

```
+----------- 5-byte header (UTLP_HDR_LEN) -----------+-- payload (<=58B) --+
| fctrl | dest | src | seq | opcode |   payload[0..57]                     |
+-------+------+-----+-----+--------+--------------------------------------+
```

`fctrl` bitfield: `addr_mode[1:0]` . `ack_req[2]` . `direction[3]`
(0 = downlink, 1 = uplink) . `version[5:4]` . `flags[7:6]`.

**Address modes:** `UNICAST` (dest = short addr), `GROUPCAST` (dest = group
0..254), `BROADCAST` (dest = 0xFF).

**Reserved addresses:** `0x00` = router, `0xFF` = broadcast. Short addrs 1..63
for tubes.

## 4.2 Opcodes

| Downlink (router -> device)              | Uplink (device -> router, bit7 set)          |
|------------------------------------------|----------------------------------------------|
| `0x01` BEACON                            | `0x80` ADV                                   |
| `0x02` PAIR_REQ                          | `0x81` PAIR_ACK                              |
| `0x03` ASSIGN                            | `0x82` ASSIGN_ACK                            |
| `0x04` UNPAIR                            | `0x83` STATUS_RESP                           |
| `0x05` STATUS_REQ                        | `0x84` ACK                                   |
| `0x06` POLL                              | `0x85` NACK                                  |
| `0x10` CMD                               | `0x86` ID_RESP                               |
| `0x11` EFFECT / `0x12` DMX / `0x13` DATA |                                              |

`UTLP_OP_IS_UPLINK(op)` = `(op & 0x80) != 0`.

## 4.3 Key payload structs

- **`utlp_beacon_t`** (0x01): `t_now:u32, sf_id:u16, hop_index:u16, slot_owner:u8, flags:u8`
- **`utlp_assign_t`** (0x03): `static_id:u32, short_addr:u8, group_mask:32B, net_seed:u32`
- **`utlp_adv_t`** (0x80): `static_id:u32, dev_type, fw_major, fw_minor, caps, pixel_count:u16`
- **`utlp_effect_t`** (0x11): `effect_id, speed, intensity, flags, t_future:u32, phase_seed:u32, params[8]`
- **`utlp_dmx_t`** (0x12): `universe:u16, offset:u16, len:u8, data[48]`
- **`utlp_status_t`** (0x83): `rssi:i8, lqi, temp_c, vbus_mv:u16, uptime_s:u32, fault_flags:u16, clock_skew_ppm:i16`

**Group mask** is a 256-bit bitmap (`UTLP_GROUP_BYTES = 32`): group `g` -> byte
`g/8`, bit `g%8`. Helpers: `UTLP_IN_GROUP/SET/CLR(mask, g)`.

---

# 5. Functions — parameters, behaviour, expected output

## 5.1 `utlp_phy.h` — the 3 platform hooks (implemented in cc1101.c)

| Function                      | Params                          | Returns / Effect                                                                                                  |
|-------------------------------|---------------------------------|-------------------------------------------------------------------------------------------------------------------|
| `utlp_phy_send(buf, len)`     | `const uint8_t* buf, uint8_t len` | Flip to TX, write length+payload to FIFO, strobe STX, wait for auto-return to RX. **0** ok, **-1** bad len, **-2** TX stalled. |
| `utlp_phy_set_channel(ch)`    | `uint8_t ch`                    | Writes CHANNR register. No return.                                                                                |
| `utlp_phy_timestamp()`        | —                               | `uint32_t` monotonic us (`esp_timer_get_time`), wraps ~71 min.                                                    |

## 5.2 `utlp_router.h` — master API

### Lifecycle

| Function             | Params                 | Behaviour / Expected output                                                                                       |
|----------------------|------------------------|-------------------------------------------------------------------------------------------------------------------|
| `utlp_router_init`   | `r, uint32_t net_seed` | Zeroes struct, `state = OPERATIONAL`, stores seed, `tick = timestamp()`.                                          |
| `utlp_router_tick`   | `r`                    | One superframe: hop channel -> beacon -> poll one device round-robin -> liveness drop (>8 missed fires `evt_device_lost`). Call once / 25 ms. |

### Pairing

| Function                       | Params                                              | Behaviour / Returns                                                                 |
|--------------------------------|-----------------------------------------------------|--------------------------------------------------------------------------------------|
| `utlp_router_enter_pair_mode`  | `r`                                                 | `state = PAIRING`, parks radio on pair channel 0. Advertisers now register in on_rx. |
| `utlp_router_exit_pair_mode`   | `r`                                                 | `state = OPERATIONAL`.                                                                |
| `utlp_router_pair_device`      | `r, uint32_t static_id`                             | Find-or-create record, allocate short addr, broadcast `ASSIGN` (ack_req). Fires `evt_device_joined`. Returns **0** ok, **-1** full. |
| `utlp_router_pair_all`         | `r`                                                 | Assigns every still-`DISCOVERED` row in one sweep. Returns **count newly assigned**. |
| `utlp_router_set_auto_pair`    | `r, bool enable`                                    | Sets flag; when on, advertisers assigned on sight in the RX path.                    |
| `utlp_router_restore_device`   | `r, static_id, short_addr, dev_type, group_mask*`   | Re-insert from NVS **without** TX-ing ASSIGN; comes back `online = false`. **0** ok, **-1** full/reserved/duplicate. |
| `utlp_router_unpair`           | `r, uint8_t short_addr`                             | TX unicast `UNPAIR`, then compacts registry array. **0** ok, **-1** not found.       |

### Registry (read-only accessors)

| Function                         | Returns                                                  |
|----------------------------------|----------------------------------------------------------|
| `utlp_router_device_count(r)`    | `uint8_t` number of rows                                 |
| `utlp_router_get_device(r, idx)` | `const utlp_device_rec_t*` or `NULL` if `idx >= count`   |
| `utlp_router_find(r, short_addr)`| `const utlp_device_rec_t*` or `NULL`                     |

### Grouping / downlink

| Function                        | Params                                  | Behaviour / Returns                                                                  |
|---------------------------------|-----------------------------------------|--------------------------------------------------------------------------------------|
| `utlp_router_set_groups`        | `r, short_addr, group_mask*`            | Updates record mask, re-sends `ASSIGN` (unicast, ack_req) carrying new mask. **0** / **-1**. |
| `utlp_router_unicast`           | `r, addr, op, p, len, bool ack_req`     | One unicast frame. **0** / **-1** (len > 58).                                        |
| `utlp_router_groupcast`         | `r, group, op, p, len`                  | Groupcast (no ack). **-1** if `group >= 255`.                                        |
| `utlp_router_broadcast`         | `r, op, p, len`                         | Broadcast (no ack). **0** / **-1**.                                                  |
| `utlp_router_send_dmx`          | `r, universe, data*, len:u16`           | Slices universe into <=48-byte broadcast `DMX` frames, each tagged with offset. **0** all sent / first error rc. |
| `utlp_router_schedule_effect`   | `r, target, mode, fx*, delay_ticks`     | Copies fx, stamps `t_future = now + delay`, fills `phase_seed` if 0, TX-es `EFFECT`. **0** / **-1**. |

### Time & sync

| Function                        | Returns                                                                                                   |
|---------------------------------|-----------------------------------------------------------------------------------------------------------|
| `utlp_router_emit_beacon(r)`    | Broadcasts beacon (t_now, sf_id, hop, slot_owner). void.                                                  |
| `utlp_router_now(r)`            | `uint32_t` = `utlp_phy_timestamp()`                                                                       |
| `utlp_router_hop_channel(r)`    | `uint8_t` 1..49 (deterministic LCG of `net_seed` + `sf_id`); returns 0 while PAIRING.                     |

### RX entry

| Function               | Params                          | Behaviour                                                                                                                                                  |
|------------------------|---------------------------------|------------------------------------------------------------------------------------------------------------------------------------------------------------|
| `utlp_router_on_rx`    | `r, f*, len, rssi, lqi`         | Validates len & uplink bit; dispatches by opcode — `ADV` (register/auto-assign in pair mode -> `evt_device_joined`), `STATUS_RESP` (update metrics, online, `evt_status`), `ACK`/`ASSIGN_ACK`/`PAIR_ACK` (mark online). Ignores reflected downlink. |

## 5.3 `utlp_events.h` — weak callbacks (overridden in main.c)

| Callback                          | Fired when                  | main.c action                                       |
|-----------------------------------|-----------------------------|------------------------------------------------------|
| `utlp_evt_device_joined(d)`       | device discovered/assigned  | BLE notify `EVT_JOINED`; if auto-paired, `router_store_save` |
| `utlp_evt_device_lost(d)`         | missed liveness window      | BLE notify `EVT_LOST`                                |
| `utlp_evt_status(addr, s)`        | poll status returned        | BLE notify `EVT_STATUS`                              |

## 5.4 `router_ctl.h` — BLE byte codec (pure, host-testable)

| Function                    | Params               | Returns / Behaviour                                                                                                              |
|-----------------------------|----------------------|----------------------------------------------------------------------------------------------------------------------------------|
| `router_ctl_on_cmd`         | `r, p*, len`         | Parse opcode byte 0, dispatch to `utlp_router_*`. Returns **1** if persistent state changed (pair/unpair/groups/pair_all/auto_pair), **0** for transient (effect/DMX/status). |
| `router_ctl_devsnap`        | `r, out*, max`       | Encodes `u8 count` + per-device `static_id(4) addr(1) groups(32) type(1) rssi(1) online(1)`. Returns bytes written.             |
| `router_ctl_enc_joined`     | `d*, out*`           | `[0x81][static_id:4][addr][rssi]` -> returns 7.                                                                                  |
| `router_ctl_enc_lost`       | `addr, out*`         | `[0x82][addr]` -> returns 2.                                                                                                     |
| `router_ctl_enc_status`     | `addr, s*, out*`     | `[0x83][addr][utlp_status_t]` -> returns 2 + sizeof.                                                                             |

**CMD opcode map (app -> router):** `0x01` ARM_PAIR . `0x02` DISARM_PAIR . `0x03`
PAIR_OK(+u32 sid) . `0x04` UNPAIR(+u8) . `0x05` SET_GROUPS(+u8 addr, 32B) . `0x06`
EFFECT(+mode, target, effect) . `0x07` DMX(+u16 universe, u8 len, data) . `0x08`
STATUS_REQ(+u8) . `0x09` PAIR_ALL . `0x0A` AUTO_PAIR(+u8).

Effect lead is `ROUTER_CTL_EFFECT_LEAD_TICKS = 50000 us` (~2 superframes).

## 5.5 `cc1101.h` — radio driver

| Function                              | Params               | Returns / Behaviour                                                                                                       |
|---------------------------------------|----------------------|---------------------------------------------------------------------------------------------------------------------------|
| `cc1101_init(rx_cb)`                  | `cc1101_rx_cb_t`     | SPI bus + device, manual CS, reset strobe, write register block (868 MHz / ~40 kBaud 2-FSK), read PARTNUM/VERSION, install GDO0 negedge ISR, start `rx_task`, enter RX. `esp_err_t`. |
| `cc1101_present()`                    | —                    | `bool` — true if VERSION read back sane (not 0x00 / 0xFF).                                                                |
| `cc1101_write_reg/read_reg/strobe`    | low-level            | Diagnostic register access (status regs 0x30-0x3D auto-use burst bit).                                                    |

**RX path:** GDO0 falling edge -> ISR gives semaphore -> `rx_task` reads RXBYTES
(handles overflow), reads length byte, burst-reads payload + 2 status bytes,
checks CRC, converts raw RSSI to dBm (`raw/2 - 74`), invokes
`rx_cb(buf, len, rssi_dbm, lqi)`.

## 5.6 `router_ble.h` — NimBLE transport

| Function                  | Params                                | Returns                                                          |
|---------------------------|---------------------------------------|------------------------------------------------------------------|
| `router_ble_init`         | `name, cmd_cb, dev_cb, info_cb`       | NVS + NimBLE host + GATT service + advertise. `esp_err_t`.       |
| `router_ble_notify`       | `data*, len`                          | Push EVT notification. **0** ok, **-1** no subscriber, **-2/-3** mbuf/notify error. |
| `router_ble_connected`    | —                                     | `bool`                                                           |

GATT service `A1B2C3D4-1000-4000-8000-0000000000xx`: CMD(...02 write),
EVT(...03 notify), DEV(...04 read), INFO(...05 read). INFO read returns
`mac[6] router_id:u32 fw_major fw_minor name_len name[]`.

## 5.7 `router_store.h` — NVS persistence

| Function                  | Params  | Returns / Behaviour                                                                                              |
|---------------------------|---------|------------------------------------------------------------------------------------------------------------------|
| `router_store_load(r)`    | `r`     | Read blob from `utlp_reg/reg`, restore each enrolled row via `utlp_router_restore_device`, restore auto_pair. First-boot/missing = `ESP_OK` (empty). |
| `router_store_save(r)`    | `r`     | Write `[ver][auto_pair][count]` + rows `[sid:4][addr][type][groups:32]`. Skips DISCOVERED rows. `esp_err_t`.     |
| `router_store_erase()`    | —       | `nvs_erase_all` (factory reset). `esp_err_t`.                                                                    |

## 5.8 `router_btn.h` — button gestures

| Function                              | Params                  | Behaviour                                                                                                                  |
|---------------------------------------|-------------------------|---------------------------------------------------------------------------------------------------------------------------|
| `router_btn_init(on_short, on_long)`  | two `router_btn_cb_t`   | Configures GPIO + 20 ms poll task. **Short** (released before `LONG_MS`, past debounce) -> `on_short` (main.c: deep sleep, wake on button). **Long** (held >= `LONG_MS`, fires once while held) -> `on_long` (main.c: erase pairings + reboot). |

---

# 6. End-to-end pairing flow (what travels each link)

**Manual per-device:**

```
app  --CMD ARM_PAIR(0x01)-->  router: state=PAIRING, hop->ch0
tube (button) --ADV(0x80,static_id)-->  router: register, evt_joined
router --EVT_JOINED(0x81)-->  app   (short_addr still 0xFF = discovered)
app  --CMD PAIR_OK(0x03,sid)-->  router: alloc addr, broadcast ASSIGN(0x03)
tube --ASSIGN_ACK(0x82)-->  router: online=true; tube locks to next beacon
router_store_save -> NVS
```

**Bulk:** `ARM_PAIR` -> all tubes advertise -> one `PAIR_ALL(0x09)` assigns every
discovered tube (one ASSIGN frame each).

**Auto-pair:** `AUTO_PAIR 1 (0x0A)` -> each advertiser assigned the instant heard,
persisted from the RX path; `AUTO_PAIR 0` or `DISARM_PAIR` closes it.

---

# 7. Tests (host, no hardware — Ceedling / Unity / CMock)

`test/` mocks exactly the `utlp_phy_*` surface and the `utlp_evt_*` callbacks,
covering the portable core: `test_utlp_protocol.c` (wire format/bitfields),
`test_utlp_router.c` (state machine/pairing/scheduling), `test_router_ctl.c`
(byte codec), `test_utlp_radio_io.c` (TX/RX framing). Run with `./test/run.sh`
(32 tests). The cc1101 / NimBLE / app-glue layers are on-target only.

---

# 8. CC1101 wiring (defaults — change in `menuconfig -> CC1101 radio`)

| CC1101     | ESP32-S3 GPIO          |
|------------|------------------------|
| SCLK       | 12                     |
| MISO (SO)  | 13                     |
| MOSI (SI)  | 11                     |
| CSn        | 10                     |
| GDO0       | 9 (end-of-packet IRQ)  |
| VDD        | 3V3                    |
| GND        | GND                    |

Radio config block is a working **868 MHz / ~40 kBaud 2-FSK** starting point
(mirrors the STM32 tube). Regenerate with TI SmartRF Studio for the final band /
data rate / deviation before range testing.
