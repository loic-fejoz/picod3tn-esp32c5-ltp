# picoD3TN on ESP32-C5 Roadmap (LTP + ESP-NOW)

Goal: Build a small `no_std` DTN Bundle Protocol Agent (BPA) node on an **ESP32-C5** using `libpicod3tn`, `hardy-ltp` (from `../dtn-postmaster/dtnpm-cla-ltp-kiss/ltp`), and **ESP-NOW** (adapted from `../sdr-pdu/esp-pdu-firmware`), interoperating over the air with a desktop BPA running `dtnpm-cla-ltp-kiss` + `esp-pdu-firmware` TNC, and hosting local embedded endpoints (I²C sensor, LED, switch).

## Architecture Notes

- **`hardy-ltp`** (`ltp/Cargo.toml`) is pure `#![no_std]` + `alloc`, sans-I/O, and does not depend on `hardy-bpv7` (no version conflict with `libpicod3tn`).
- **`esp-pdu-firmware`** already provides the ESP32-C5 `esp-hal` / `esp-rtos` / `esp-radio` (ESP-NOW 2.4/5 GHz) / `esp-alloc` / `embassy-executor` stack.
- **Over-the-air compatibility:** `esp-pdu-firmware` strips KISS framing before transmitting over ESP-NOW (`MAX_ESPNOW_PDU_LEN = 250`), so the ESP32-C5 can run `hardy-ltp` (`default-features = false`, no KISS needed on-device) directly over ESP-NOW and talk straight to the desktop `dtnpm-cla-ltp-kiss` + `esp-pdu-firmware` TNC.

## Hardware

Use the ESP32C5 identified by `/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_10:BD:A3:C7:E9:20-if00`

---

## Phase 0 — Crate Setup & Compilation Proof

- [x] Create a standalone `picod3tn-esp32c5` crate (matching `../pico3dtn/doc/project.md`'s non-workspace layout).
- [x] Add dependencies in `picod3tn-esp32c5/Cargo.toml`:
  - [x] `libpicod3tn` (`default-features = false`, `no_std`)
  - [x] `hardy-ltp` (`path = "../dtn-postmaster/dtnpm-cla-ltp-kiss/ltp"`, `default-features = false`) — not the outer `dtnpm-cla-ltp-kiss` crate
  - [x] ESP32-C5 stack from `../esp-pdu-firmware/Cargo.toml`: `esp-hal`, `esp-bootloader-esp-idf`, `esp-rtos`, `esp-radio` (`wifi`, `esp-now`, `esp-alloc`), `esp-alloc`, `embassy-executor`, `embassy-futures`, `embassy-sync`, `embassy-time`
- [x] Configure `.cargo/config.toml` for `riscv32imac-unknown-none-elf` (linker args, `build-std = ["alloc", "core"]`, `--cfg getrandom_backend="custom"`).
- [x] Port 32-bit `hardy-bpv7` workarounds from `picod3tn-rp235x`:
  - [x] `portable-atomic = "1"` for 64-bit atomics on RV32IMAC
  - [x] Custom `getrandom` backends (`0.2` + `>= 0.3`) wired to `esp_hal::rng::Rng`
- [x] **Exit criterion:** `cargo build --target riscv32imac-unknown-none-elf` succeeds with both `libpicod3tn` and `hardy-ltp` linked.

## Phase 1 — ESP32-C5 + ESP-NOW Radio Bring-Up

- [x] Port Wi-Fi / ESP-NOW initialization (2.4 GHz or 5 GHz band, channel, PHY rate, broadcast/unicast peer setup) and heap allocation (`128 * 1024`) from `../sdr-pdu/esp-pdu-firmware/src/main.rs`.
- [x] Drop the USB-serial KISS TNC bridge and keep USB Serial/JTAG for debug logging (`esp-println` or `defmt`).
- [x] **Exit criterion:** ESP32-C5 exchanges raw test ESP-NOW frames with the desktop `esp-pdu-firmware` TNC.

## Phase 2 — `no_std` LTP-over-ESP-NOW CLA Driver

- [x] Implement a lightweight Embassy driver around `hardy_ltp::engine::Engine` (a minimal `no_std` counterpart to `dtnpm-cla-ltp-kiss/src/driver.rs`):
  - [x] Configure `EngineConfig` with `max_segment_size <= 250` bytes (`MAX_ESPNOW_PDU_LEN`), bounded `max_block_size`, and 1–2 concurrent sessions.
  - [x] Drive the sans-I/O `Engine` in a `select3` loop using `embassy_time::Instant` (in µs):
    - [x] ESP-NOW RX → `engine.receive_segment(now_us, &frame)` → forward `Notice::RedPartReceived` (or green EOB) payload to the BPA
    - [x] Outbound bundle queue → `engine.transmit_block(...)`
    - [x] LTP timer deadline → `embassy_time::Timer::at(...)` → `engine.poll_timers(now_us)`
  - [x] Drain outbound LTP segments to `EspNowSender` with light pacing / awaiting `send_async` to avoid overrunning ESP-NOW TX buffers.
- [x] **Exit criterion:** Reliable multi-segment LTP red-part transfer (including retransmission on packet loss) between the ESP32-C5 and desktop `dtn-postmaster` over ESP-NOW.

## Phase 3 — `no_std` Spool & Minimal Edge BPA

- [x] Implement a bounded `no_std` `Spool` (satisfying `libpicod3tn/src/spool.rs`) using `critical_section::Mutex` + `embassy_sync` wakers/channels instead of `tokio::sync::Notify`, with strict max bundle count / byte limits.
  - [ ] *(Optional)* Contribute this generic `no_std` `MemSpool` back to `libpicod3tn` so `picod3tn-rp235x` can share it.
- [x] Implement minimal `no_std` BPA tasks modeled on `picod3tn/src/tasks.rs`:
  - [x] **Dispatcher:** local node EID → local delivery; all other destinations → forward
  - [x] **Static Router / Forwarder:** single default next-hop to the desktop BPA's LTP engine ID (no dynamic FIB or AAPv2 socket server needed on-device)
- [x] Implement BPv7 clock strategy (`libpicod3tn/src/time.rs`):
  - [x] Start with DTN time `0` (unknown clock + monotonic sequence numbers per RFC 9171 §4.2.7)
  - [ ] *(Optional)* Add clock sync from the desktop later
- [x] **Exit criterion:** End-to-end BPv7 echo (`ipn:<esp-node>.7`) from desktop BPA → `dtnpm-cla-ltp-kiss` → `esp-pdu-firmware` → ESP-NOW → `picod3tn-esp32c5` and back.

## Phase 4 — Embedded App Endpoints (I²C Sensor, LED, Switch)

- [ ] Run local DTN services as native Embassy tasks directly on the `Spool` (no AAPv2 overhead):
  - [ ] **I²C sensor task** (`esp_hal::i2c::master::I2c` + `embedded-hal-async` driver): periodically read sensor data, build a BPv7 bundle via `hardy_bpv7::builder::Builder` (compact CBOR payload), and submit to `spool.put(...)` addressed to the desktop collector EID.
  - [x] **Switch / button task** (`esp_hal::gpio::Input` + async edge wait + debounce): trigger an on-demand event/telemetry bundle.
  - [x] **LED actuator task** (`esp_hal::gpio::Output`): await `spool.deliver(...)` on a dedicated local service number (e.g., `ipn:<esp-node>.11`), toggle/blink LED per bundle payload, and optionally send an acknowledgment bundle back.

## Phase 5 — Hardening (Later)

- [ ] Profile peak `esp-alloc` heap usage under LTP retransmissions and keep the `MwdtStage` watchdog reset pattern from `esp-pdu-firmware`.
- [ ] *(Optional)* Add flash/NVS persistence for unsent bundles across reboots.
- [ ] *(Optional)* Add deep-sleep duty cycling for battery-powered operation.

---

## Key Risks & Watch-Outs

- [ ] **Heap headroom (128 KB internal SRAM):** `esp-radio` + `hardy-bpv7` parsing + `hardy-ltp` reassembly + `Spool` share internal SRAM (unless using a PSRAM module); keep `max_block_size`, max LTP sessions, and spool queue depth tightly bounded.
- [ ] **ESP-NOW TX pacing:** Back-to-back LTP segment bursts can overrun ESP-NOW's TX queue; pace or await `EspNowSender::send_async` per segment.
- [ ] **`libpicod3tn` `no_std` gaps:** `memspool` and the application tasks in `picod3tn` are currently `std`/`tokio`-only and must be implemented for `no_std` Embassy.
