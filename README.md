# picod3tn-esp32c5-ltp

A `no_std` Rust + Embassy **DTN Bundle Protocol v7 (BPv7)** node running on a **Seeed Studio XIAO ESP32-C5** (RISC-V), using [picoD3TN](https://gitlab.com/d3tn/picod3tn) for BPv7 and my own Licklider Transmission Protocol (LTP) implementation over **ESP-NOW** (5.6 GHz by default, 2.4 GHz optional), interoperating with my **[Hardy](https://github.com/ricktaylor/hardy/)**-based [**DTN-Postmaster**](https://github.com/DTN-Postmaster).

> [!WARNING]
> **RF Transmission & Local Regulations:** This firmware transmits radio-frequency packets over the air via ESP-NOW (defaulting to **5.6 GHz channel 149** or **2.4 GHz channel 1** at up to **20 dBm** TX power). Before building or flashing, verify that the selected band, channel, country code, DFS/TPC rules, and transmit power comply with your local spectrum regulations.

## Demo Video

[![Demo video: picod3tn on ESP32-C5 with DTN-Postmaster](assets/demo-thumbnail.jpg)](https://youtu.be/gTbMJUjewHw)

Watch it in action with DTN-Postmaster: **https://youtu.be/gTbMJUjewHw**

The unedited demo shows:
1. Enabling the LTP CLA in DTN-Postmaster via a second ESP32-C5 acting as an ESP-NOW KISS TNC.
2. Pressing **Button B** on the ESP32-C5 to immediately deliver a BPv7 health text report bundle to DTN-Postmaster.
3. Sending BPv7 control bundles from DTN-Postmaster to turn on, turn off, and blink both LEDs (with ACK bundles returned by picoD3TN).
4. Viewing live periodic **SenML/CBOR** telemetry (battery voltage, RSSI, heap usage) on the DTN-Postmaster SenML dashboard as sent by the ESP32C5.

## Architecture & Features

- **BPv7 Edge BPA (`libpicod3tn` + `EmbassySpool`)**:
  - Local node identities: `ipn:2.0` and `dtn://esp32c5` (static forwarding to desktop peer `ipn:1.0` / LTP engine `1`).
  - Bounded in-memory spool (`32 KiB` max): `8` general bundle slots plus `2` reserved slots dedicated to SenML telemetry so regular traffic cannot starve telemetry.
- **LTP over ESP-NOW (`hardy-ltp` + `esp-radio`)**:
  - Sans-I/O `hardy_ltp::engine::Engine` bridged directly over `250 B` ESP-NOW frames.
  - Default **5.6 GHz** (`band-5g`, channel `149`, 802.11a `6 Mbps`, `20.00 dBm` TX); optional **2.4 GHz** (`band-2g`, channel `1`, 802.11b `1 Mbps`).
- **Reboot-safe Session & Timestamp Seeding**:
  - Hardware TRNG sampled after Wi-Fi/RF initialization seeds both LTP `initial_session_number` (RFC 5326) and BPv7 `CreationTimestamp` `sequence_number` (RFC 9171 §4.2.7 unknown wall clock), preventing duplicate-session/duplicate-bundle drops across node resets.
- **Watchdog**: `8 s` hardware TIMG0 watchdog (`MwdtStage::Stage0`).

## Endpoints & Services

| Service | EIDs | Direction / Behavior |
| --- | --- | --- |
| **Echo** | `ipn:2.7`, `dtn://esp32c5/echo` | Reflects received BPv7 payloads back to the source EID (`60 s` lifetime). |
| **User LED** | `ipn:2.47`, `dtn://esp32c5/user-led` | Controls `GPIO27` (active-low). Accepts `on`, `off`, `blink <ms>` (`50`–`60000` ms) and sends an ACK bundle. |
| **D1 LED** | `ipn:2.20`, `dtn://esp32c5/d1-led` | Controls `GPIO0` (active-high). Accepts `on`, `off`, `blink <ms>` (`50`–`60000` ms) and sends an ACK bundle. |
| **Button B Health** | `dtn://esp32c5/b-button` → `dtn://f4jxq-2/chat` | Debounced (`50 ms`) press + release sends a text health report (uptime, battery V/%, heap, spool, RSSI, LTP sessions, LED modes). |
| **SenML Telemetry** | `dtn://esp32c5/senml` → `dtn://f4jxq-2/senml` | Sends RFC 8428 CBOR-encoded telemetry every `20 s` (`300 s` lifetime, units every `10` bundles, max `2` queued with oldest eviction): battery (`V`), RSSI (`dBm`), heap used (`B`). |

## Hardware & Pinout (Seeed Studio XIAO ESP32-C5)

| Function | GPIO | Notes |
| --- | --- | --- |
| User LED | `GPIO27` | Onboard LED, active-low (starts off) |
| External D1 LED | `GPIO0` | External LED, active-high (starts off) |
| Button B | `GPIO28` | Internal pull-up, active-low |
| Battery ADC | `GPIO6` (`ADC1`) | 11 dB attenuation, curve-calibrated, 16-sample average |
| Battery Divider Enable | `GPIO26` | Enables 1:2 voltage divider during sampling |

## Prerequisites

- Rust toolchain with the `riscv32imac-unknown-none-elf` target (`rustup target add riscv32imac-unknown-none-elf`)
- `espflash` for flashing and serial monitoring
- Sibling repositories referenced by relative paths in `Cargo.toml`:
  - `../picod3tn/libpicod3tn`
  - `../dtn-postmaster/dtnpm-cla-ltp-kiss/ltp`

## Build & Flash

Build and lint for the default **5.6 GHz** band (`band-5g`):

```bash
cargo build --release --target riscv32imac-unknown-none-elf
```

Or build for **2.4 GHz** (`band-2g`):

```bash
cargo build --release --target riscv32imac-unknown-none-elf --no-default-features --features band-2g
```

Flash and open the USB-Serial-JTAG monitor:

```bash
espflash flash --monitor target/riscv32imac-unknown-none-elf/release/picod3tn-esp32c5
```

## Project Layout

- `src/main.rs` — Hardware init, watchdog, TRNG seeding, and Embassy task orchestration
- `src/radio.rs` — Wi-Fi & ESP-NOW initialization (`band-5g` / `band-2g`)
- `src/ltp.rs` — `hardy-ltp` sans-I/O driver over ESP-NOW
- `src/spool.rs` — Bounded `EmbassySpool` with reserved SenML slots and RFC 9171 §4.2.7 clock/sequence allocator
- `src/bpa.rs` — Edge BPA dispatcher, static router/forwarder, LTP CLA bridge, and echo endpoint
- `src/led.rs` — Reusable LED command endpoint (`on`, `off`, `blink <ms>`) with ACK replies
- `src/button.rs` — Button B debounced task and `BatteryMonitor` ADC driver
- `src/senml.rs` — Periodic RFC 8428 SenML CBOR telemetry producer
- `src/health.rs` — Shared runtime health snapshot (RSSI, LTP sessions, LED modes)
- `src/rng.rs` — `getrandom` v0.2/v0.4 bridge to ESP32-C5 hardware RNG

## License

Dual-licensed under `Apache-2.0 OR MIT`.
