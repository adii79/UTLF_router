# router_ble — BLE control link (app ⇄ router)

The mobile app talks to the UTLP router over a single **BLE GATT service**.
This component ([router_ble.c](src/router_ble.c)) is the NimBLE peripheral that
*moves the bytes*; the *meaning* of those bytes (the CMD/EVT/DEV wire format) is
owned by [router_ctl](../router_ctl/include/router_ctl.h) and summarised below so
an app developer has everything in one place.

```
   ┌─────────────┐        BLE GATT          ┌──────────────────┐   UTLP/UHF   ┌────────┐
   │  Mobile app │  ◀──────────────────────▶ │  ESP32-S3 router │  ◀────────▶  │  Tubes │
   │  (central)  │   CMD / EVT / DEV chars   │  (peripheral)    │   (CC1101)   │ (STM32)│
   └─────────────┘                           └──────────────────┘              └────────┘
```

The app is the **GATT client (central)**. The router is the **peripheral**: it
advertises, accepts one connection, and exposes the service below.

---

## 1. Discover & connect

| | |
|---|---|
| **Advertised name** | `utlp-router-XXXX` — `XXXX` = last 2 bytes of the router's BT MAC, hex |
| **Advertising** | General-discoverable, BR/EDR unsupported, 128-bit service UUID in the payload |
| **Connection** | One central at a time; the router re-advertises automatically on disconnect |
| **Bonding/pairing** | None at the BLE layer (no passkey). "Pairing" in this API means enrolling *light tubes*, not BLE bonding |

Scan for the service UUID (or the `utlp-router-` name prefix), connect, then
discover the service and its three characteristics.

> **Tip:** negotiate a larger ATT MTU right after connecting (e.g. 247). The
> default 23-byte MTU caps each transfer at 20 bytes, which truncates the DEV
> snapshot and limits DMX payloads.

---

## 2. GATT service & characteristics

**Service UUID:** `A1B2C3D4-1000-4000-8000-000000000001`

| Char | UUID | Properties | Direction | Purpose |
|------|------|-----------|-----------|---------|
| **CMD** | `…-000000000002` | Write, Write-No-Response | app → router | Commands (pair, effect, DMX, groups…) |
| **EVT** | `…-000000000003` | Notify | router → app | Asynchronous events (joined / lost / status) |
| **DEV** | `…-000000000004` | Read | app → router | Read a snapshot of the device registry |
| **INFO** | `…-000000000005` | Read | app → router | Read the router's stable identity (see §2a) |

The `…` is the common prefix `A1B2C3D4-1000-4000-8000-0000000000`.

**Usage:**
- **Write** a CMD frame to send a command. Write-No-Response is fine for fire-and-forget.
- **Subscribe** to EVT (write the CCCD) to receive notifications.
- **Read** DEV any time to get the full current device list.

All multi-byte integers are **little-endian**. Every CMD/EVT frame is
`[opcode:1][payload…]`.

---

## 2a. INFO — stable router identity (read)

A deployment can have **several routers**. The advertised name
(`utlp-router-XXXX`) is only the last 2 MAC bytes and can collide, so an app
that lists/manages multiple routers should read **INFO** right after connecting
and key each router on its **MAC** (the factory-unique, hardcoded id).

A single read of the INFO characteristic returns:

```
[mac:u8[6]][router_id:u32][fw_major:u8][fw_minor:u8][name_len:u8][name:name_len]
```

| Field | Type | Meaning |
|-------|------|---------|
| `mac`        | `u8[6]` | Factory BT MAC — the unique hardcoded router id. Use as the primary key. |
| `router_id`  | `u32`   | Convenience 32-bit id derived from the MAC (also the radio net seed). |
| `fw_major/minor` | `u8`,`u8` | Firmware version. |
| `name_len` + `name` | `u8` + bytes | The advertised name, for display. |

**Multi-router app flow:** scan → for each `utlp-router-*` found, connect and
read INFO → store the router under its `mac` → show the list and let the user
pick which router to control. Each router keeps its *own* enrolled-tube
registry, persisted on the router (see §9), so pairings survive reboots.

---

## 3. CMD — app → router

Write these to the **CMD** characteristic. Opcodes and layouts come from
[router_ctl.h](../router_ctl/include/router_ctl.h).

| Opcode | Name | Payload | Notes |
|-------:|------|---------|-------|
| `0x01` | `ARM_PAIR`    | — | Enter pairing mode; tubes heard while armed surface as `JOINED` events |
| `0x02` | `DISARM_PAIR` | — | Leave pairing mode |
| `0x03` | `PAIR_OK`     | `u32 static_id` | Enrol the tube with this factory serial (assigns it a short address) |
| `0x04` | `UNPAIR`      | `u8 addr` | Remove the tube at this short address |
| `0x05` | `SET_GROUPS`  | `u8 addr`, `u8[32] mask` | Set the 256-bit group bitmap for a tube |
| `0x06` | `EFFECT`      | `u8 mode`, `u8 target`, `effect[20]` | Schedule a synced effect (see below) |
| `0x07` | `DMX`         | `u16 universe`, `u8 len`, `u8[len] data` | Push raw DMX channel data |
| `0x08` | `STATUS_REQ`  | `u8 addr` | Poll one tube; the reply arrives later as an `EVT_STATUS` notification |
| `0x09` | `PAIR_ALL`    | — | Enrol **every** discovered-but-unassigned tube in one sweep |
| `0x0A` | `AUTO_PAIR`   | `u8 enable` | `1` = assign every tube heard in pair mode on sight; `0` = off |

Commands that are too short for their declared payload are **silently ignored**.

### EFFECT payload (opcode `0x06`)

`[mode:1][target:1][effect:20]`

- **mode** — addressing for the effect: `0` unicast, `1` groupcast, `2` broadcast.
- **target** — short address (unicast), group id 0–254 (groupcast), or ignored (broadcast).
- **effect** — a packed 20-byte `utlp_effect_t`:

  | Off | Field | Type | |
  |----:|-------|------|---|
  | 0 | `effect_id`  | `u8`  | which pattern |
  | 1 | `speed`      | `u8`  | |
  | 2 | `intensity`  | `u8`  | |
  | 3 | `flags`      | `u8`  | |
  | 4 | `t_future`   | `u32` | **set by the router — send 0** |
  | 8 | `phase_seed` | `u32` | cross-tube phase; **send 0** to let the router derive it |
  | 12 | `params[8]` | `u8[8]` | effect-specific |

  The router stamps `t_future` ≈ 50 ms ahead so every tube renders in sync, and
  fills `phase_seed` from the net seed when you send `0`. So the app only sets
  `effect_id` / `speed` / `intensity` / `flags` / `params`.

### DMX payload (opcode `0x07`)

`[universe:u16][len:u8][data:len]`. The router rebroadcasts the channel data
(auto-sliced into radio frames internally). Because a CMD write is capped at 256
bytes, `len ≤ 251` per command — split a full universe across several writes
using the channel offset implied by send order, or send multiple `DMX` commands.

---

## 4. EVT — router → app (notifications)

Subscribe to **EVT**. Each notification is `[opcode:1][payload…]`.

| Opcode | Name | Payload | Meaning |
|-------:|------|---------|---------|
| `0x81` | `JOINED` | `u32 static_id`, `u8 addr`, `i8 rssi` | A tube was enrolled / re-appeared |
| `0x82` | `LOST`   | `u8 addr` | A tube went silent (missed too many beacons) |
| `0x83` | `STATUS` | `u8 addr`, `status[13]` | Reply to a `STATUS_REQ` (or a pushed status) |

### STATUS payload (`utlp_status_t`, 13 bytes)

| Off | Field | Type |
|----:|-------|------|
| 0 | `rssi`           | `i8` |
| 1 | `lqi`            | `u8` |
| 2 | `temp_c`         | `u8` |
| 3 | `vbus_mv`        | `u16` |
| 5 | `uptime_s`       | `u32` |
| 9 | `fault_flags`    | `u16` |
| 11 | `clock_skew_ppm`| `i16` |

---

## 5. DEV — registry snapshot (read)

A single **read** of the DEV characteristic returns the whole device list:

```
[count:u8]  then `count` records, 40 bytes each:
  [static_id:u32][addr:u8][group_mask:u8[32]][dev_type:u8][rssi:i8][online:u8]
```

`online` is `1`/`0`. The snapshot is capped at 512 bytes by the firmware buffer
(~12 records); read it after a `JOINED`/`LOST` event to refresh your UI. Use a
large ATT MTU (or rely on the stack's long-read / read-blob) to fetch it whole.

---

## 6. Typical app flow

```
1.  Scan  → find "utlp-router-XXXX" (or service A1B2C3D4-…-01)
2.  Connect, raise MTU, discover service + CMD/EVT/DEV
3.  Subscribe to EVT
4.  Read DEV → populate the device list

Pairing a new tube:
5.  Write CMD 0x01 (ARM_PAIR)
6.  Receive EVT 0x81 (JOINED, static_id=…)        ← tube discovered
7.  Write CMD 0x03 (PAIR_OK, static_id)            ← confirm enrolment
        …or CMD 0x09 (PAIR_ALL) to take everything heard
8.  Write CMD 0x02 (DISARM_PAIR)

Controlling:
9.  Write CMD 0x05 (SET_GROUPS, addr, mask)        ← zone the tube
10. Write CMD 0x06 (EFFECT, mode, target, effect)  ← synced effect
11. Write CMD 0x07 (DMX, universe, len, data)      ← raw DMX
12. Write CMD 0x08 (STATUS_REQ, addr) → EVT 0x83   ← poll one tube
```

### Example byte strings

| Action | CMD bytes (hex) |
|--------|-----------------|
| Arm pairing | `01` |
| Confirm tube `0xDEADBEEF` | `03 EF BE AD DE` |
| Unpair address 9 | `04 09` |
| Broadcast effect id 3, speed 200 | `06 02 00  03 C8 00 00  00000000 00000000  0000000000000000` |
| Status request for address 7 | `08 07` |
| Enable auto-pair | `0A 01` |

(Spaces added for readability only; `t_future`/`phase_seed`/`params` shown as zeros.)

---

## 7. Firmware-side API

The router app wires this component up in [main.c](../../main/main.c). Two small
headers form the contract:

**Transport — [router_ble.h](include/router_ble.h):**

```c
esp_err_t router_ble_init(const char *name,
                          router_ble_cmd_cb_t cmd_cb,      // app wrote CMD  -> you
                          router_ble_devsnap_cb_t dev_cb); // app reads DEV  -> you fill
int  router_ble_notify(const uint8_t *data, uint16_t len); // push an EVT notification
bool router_ble_connected(void);
```

**Codec — [router_ctl.h](../router_ctl/include/router_ctl.h)** turns those raw
bytes into `utlp_router_*` calls and back:

```c
void     router_ctl_on_cmd (utlp_router_t *r, const uint8_t *p, uint16_t len);
uint16_t router_ctl_devsnap(const utlp_router_t *r, uint8_t *out, uint16_t max);
uint16_t router_ctl_enc_joined(const utlp_device_rec_t *d, uint8_t *out);
uint16_t router_ctl_enc_lost  (uint8_t addr, uint8_t *out);
uint16_t router_ctl_enc_status(uint8_t addr, const utlp_status_t *s, uint8_t *out);
```

`router_ble` is NimBLE/host-bound and not host-testable, but the codec is —
see [test/test_router_ctl.c](../../test/test_router_ctl.c) (`./test/run.sh`).

---

## 8. Notes & limits

- **Endianness:** all multi-byte fields are little-endian.
- **One central:** the router serves a single connection; it re-advertises on disconnect.
- **CMD size:** a single CMD write must be ≤ 256 bytes.
- **DEV size:** the snapshot is capped at 512 bytes (~12 records) per read.
- **Notifications:** `router_ble_notify()` only delivers when a central is connected *and* subscribed to EVT; events fired otherwise are dropped (the app should re-read DEV after subscribing).
- **MTU:** raise it after connecting for DMX and the DEV snapshot.

---

## 9. Persistence, identity & the physical button

- **Pairings persist.** The enrolled-tube registry (static_id, short address,
  groups) and the auto-pair flag are saved to NVS on every change and reloaded
  on boot, so a router keeps its fleet across reboots and power cycles.
  Restored tubes start *offline* and flip online on their first poll reply —
  the app may briefly see `online=0` in DEV after a router restart.
- **Identity is hardcoded.** A router's id is its factory BT MAC (read via
  **INFO**, §2a); it never changes. Use it as the per-router key in the app.
- **Single button, two gestures** (firmware-side, no BLE involvement):
  - **Short hold** (press & release) → the router enters **deep sleep**
    ("off"); pressing the button again wakes/boots it ("on"). BLE and the radio
    are down while asleep — the app will see the connection drop.
  - **Long hold** (≥ 5 s, configurable) → **factory reset**: the router erases
    all persisted pairings and reboots into the default *un-paired* state. The
    app should drop its cached tube list for that router and re-pair.
  - Pin, active level and the long-hold threshold are set in the firmware's
    `Router button` Kconfig (`router_btn` component; default GPIO0 / BOOT).
