# Host unit tests (Ceedling + Unity + CMock)

These run on the host (no ESP32 needed) and cover the **portable protocol
core** — [components/utlp/src/utlp_router.c](../components/utlp/src/utlp_router.c)
and the wire format in [utlp_protocol.h](../components/utlp/include/utlp_protocol.h) —
plus the **BLE control-link codec**
[router_ctl.c](../components/router_ctl/src/router_ctl.c), tested with the
router mocked.

The hardware/SDK layers are intentionally *not* covered here:

| Layer | Why not Ceedling |
|-------|------------------|
| `cc1101.c` | Bound to ESP-IDF SPI/GPIO/FreeRTOS + radio timing — belongs in on-target tests. |
| `router_ble.c` | Bound to the NimBLE host stack — moves bytes only; the byte *meaning* lives in `router_ctl.c`, which **is** covered here. |
| `main.c` | App wiring (locking + BLE transport) over the above. |

For those, use ESP-IDF's own Unity-on-target harness (`idf.py` component tests
/ `pytest-embedded`) on real hardware or QEMU.

## Run

```bash
gem install ceedling -v 0.31.1          # one-time (Ruby 2.6 → pin 0.31.1)
./test/run.sh                           # from the project root
```

`run.sh` just sets the project file and invokes Ceedling:

```bash
CEEDLING_MAIN_PROJECT_FILE=test/project.yml ceedling test:all
```

Other useful tasks: `ceedling clobber` (wipe `test/build`), `ceedling test:test_utlp_router`.

## Layout

| Path | Role |
|------|------|
| [project.yml](project.yml) | Ceedling config — mocks `utlp_phy.h` / `utlp_events.h`, source = `components/utlp/src`. |
| [test_utlp_router.c](test_utlp_router.c) | Router state machine: framing, pairing (single / pair-all / auto), DMX slicing, synced effects, polling, liveness, RX. |
| [test_utlp_radio_io.c](test_utlp_radio_io.c) | Explicit CMock mocking of the radio TX/RX (see below). |
| [test_utlp_protocol.c](test_utlp_protocol.c) | Wire-format invariants (packed struct sizes, fctrl bits, macros). |
| [test_router_ctl.c](test_router_ctl.c) | BLE control-link codec: CMD parse→router-call dispatch, EVT/DEV byte encoding, with `utlp_router` mocked. |
| [support/utlp_test_harness.*](support/) | Captures every `utlp_phy_send()` frame, a controllable clock, and event counters. |

## Mocking transmit & receive

The link is half-duplex, and the two directions are mocked differently:

- **Transmit** — the core *calls* `utlp_phy_send()`, so it's a CMock mock. Two
  styles are used: the capture harness (`StubWithCallback`, in
  `test_utlp_router.c`) for convenient inspection, and
  **`utlp_phy_send_ExpectWithArrayAndReturn`** (in `test_utlp_radio_io.c`) to
  assert the *exact* on-wire bytes — header + payload — of a frame.
- **Receive** — on hardware the CC1101 GDO0 ISR calls `utlp_router_on_rx()`. In
  the test the mocked PHY plays that role: `phy_receives()` injects a frame
  exactly as the driver would, so we drive the router's RX path directly.

`test_utlp_radio_io.c` ties them together — e.g. *receive* an advertisement and
assert the *transmit* of the resulting `ASSIGN`, and a poll→status round trip
(request out, reply in). The `:array` CMock plugin (enabled in `project.yml`)
provides the `ExpectWithArray` variants.

## How the mocking works

`utlp_router.c` only touches the outside world through two small headers, so the
test build mocks exactly those:

- [utlp_phy.h](../components/utlp/include/utlp_phy.h) → `mock_utlp_phy` — the
  radio send/channel/timestamp hooks. The harness stubs `utlp_phy_send` to
  record outgoing frames for byte-level assertions.
- [utlp_events.h](../components/utlp/include/utlp_events.h) → `mock_utlp_events`
  — the router→app callbacks. The weak on-target defaults are compiled out under
  `UTLP_UNIT_TEST` so only the mocks provide them.
