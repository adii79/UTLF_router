# UTLP Router — ESP32-S3 firmware

Master node for the **UHF Tube Lighting Protocol (UTLP)**. An ESP32-S3 owns a
half-duplex **CC1101** UHF link to STM32 light tubes and exposes a **BLE
(NimBLE)** control link to a mobile app.

```
   mobile app  ──BLE/GATT──►  ESP32-S3 router  ──CC1101 UHF──►  STM32 tubes
                              (this firmware)     (half-duplex)
```

The router is the sole scheduler of the radio medium: it beacons, pushes
downlink (commands / DMX / synced effects), and polls one device at a time for
uplink, so two slaves never collide.

## Layout

| Path | Role |
|------|------|
| [components/utlp/](components/utlp/) | Portable protocol core — wire format, router state machine, scheduler. No ESP coupling beyond the `utlp_phy_*` hooks. |
| [components/cc1101/](components/cc1101/) | CC1101 SPI driver; implements the `utlp_phy_send/_set_channel/_timestamp` hooks + GDO0 RX path. |
| [components/router_ble/](components/router_ble/) | NimBLE peripheral: one GATT service (CMD / EVT / DEV). |
| [main/main.c](main/main.c) | Wires it together: superframe task @40 fps, BLE↔router glue, event forwarding. |

## Build & flash

```bash
. ~/.espressif/v5.5.3/esp-idf/export.sh   # or use the VS Code ESP-IDF extension
idf.py set-target esp32s3                 # already the default here
idf.py build
idf.py -p /dev/cu.usbmodemXXXX flash monitor
```

Config lives in `sdkconfig.defaults` (NimBLE peripheral, 4 MB flash large
single-app partition, 1 ms FreeRTOS tick). Delete `sdkconfig` to regenerate.

## Tests

Host unit tests (Ceedling + Unity + CMock) cover the portable protocol core in
[components/utlp/](components/utlp/) — no hardware required:

```bash
gem install ceedling -v 0.31.1   # one-time (Ruby 2.6 → pin 0.31.1)
./test/run.sh                    # 32 tests
```

See [test/README.md](test/README.md) for what is and isn't covered (the
CC1101 / NimBLE / app-glue layers are on-target tests, not host unit tests).

## CC1101 wiring (defaults — change in `menuconfig → CC1101 radio`)

| CC1101 | ESP32-S3 GPIO |
|--------|---------------|
| SCLK   | 12 |
| MISO (SO) | 13 |
| MOSI (SI) | 11 |
| CSn    | 10 |
| GDO0   | 9 (end-of-packet IRQ) |
| VDD    | 3V3 |
| GND    | GND |

> The radio register block in [cc1101.c](components/cc1101/src/cc1101.c) is a
> working **433 MHz / 38.4 kBaud GFSK** starting point. Regenerate it with TI
> SmartRF Studio for the final band, data rate and deviation before range
> testing.

## BLE control protocol

Service `A1B2C3D4-1000-4000-8000-000000000001`, advertised as `utlp-router-XXXX`.

| Char | UUID tail | Props | Payload |
|------|-----------|-------|---------|
| CMD  | `…0002` | Write  | app → router commands |
| EVT  | `…0003` | Notify | router → app events |
| DEV  | `…0004` | Read   | registry snapshot |

### CMD (first byte = opcode)

| Op | Name | Args |
|----|------|------|
| `0x01` | ARM_PAIR | — (router listens for advertisers) |
| `0x02` | DISARM_PAIR | — |
| `0x03` | PAIR_OK | `u32 static_id` (confirm a heard device) |
| `0x04` | UNPAIR | `u8 short_addr` |
| `0x05` | SET_GROUPS | `u8 short_addr, u16 group_mask` |
| `0x06` | EFFECT | `u8 addr_mode, u8 target, utlp_effect_t` |
| `0x07` | DMX | `u16 universe, u8 len, data[len]` |
| `0x08` | STATUS_REQ | `u8 short_addr` |
| `0x09` | PAIR_ALL | — (enrol every discovered tube in one go) |
| `0x0A` | AUTO_PAIR | `u8 enable` (assign each advertiser on sight) |

### EVT (first byte = type)

| Type | Name | Payload |
|------|------|---------|
| `0x81` | DEVICE_JOINED | `u32 static_id, u8 addr, i8 rssi` |
| `0x82` | DEVICE_LOST | `u8 addr` |
| `0x83` | STATUS | `u8 addr, utlp_status_t` |

### DEV (read)

`u8 count`, then per device: `u32 static_id, u8 addr, u16 group_mask,
u8 dev_type, i8 rssi, u8 online`.

## Pairing flow

The router can enrol tubes one at a time **or all at once**. A device that has
advertised but not yet been given a runtime address is *discovered* (its
`short_addr` is still `0xFF` in the `DEV` snapshot / `DEVICE_JOINED` event).

**Per-device (manual confirm):**

1. App writes `ARM_PAIR` → router hops to the pair channel and listens.
2. User presses the button on a tube → it advertises (`UTLP_OP_ADV`).
3. Router surfaces it via `DEVICE_JOINED`; app confirms with `PAIR_OK`.
4. Router broadcasts `ASSIGN` (short address + group mask + net seed); the tube
   locks its clock to the next beacon and joins the TDMA superframe.

**Bulk enrol ("lock"):** arm everything, let all the tubes advertise, then send
one `PAIR_ALL` — every discovered tube is assigned an address in a single sweep
(each still gets its own `ASSIGN` frame; the medium is half-duplex, so it's one
*operator* action, not one RF burst).

**Auto-pair (open enrolment window):** send `AUTO_PAIR 1` and every advertiser
is enrolled the instant it's heard — no confirmation. Send `AUTO_PAIR 0` (or
`DISARM_PAIR`) to close the window.

## Tunables

- **Superframe period** — `SUPERFRAME_MS` in [main.c](main/main.c) (25 ms / 40 fps).
  Sets the per-device poll cadence.
- **Effect lead time** — effects are stamped `T_future` ≈ 2 superframes out so
  every tube has the frame before its render tick.
- **Channel hop set** — `utlp_router_hop_channel()` maps to channels 1..49
  (0 reserved for pairing). The slaves must run the identical LCG.
