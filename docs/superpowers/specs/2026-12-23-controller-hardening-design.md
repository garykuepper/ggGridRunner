# Controller Firmware Hardening & Wire Protocol Lock — Design

**Date:** 2026-12-23
**Scope:** `controller-firmware/`, `shared/Protocol.h` (keeps `rover-firmware/` source-compatible), and upstream fork `garykuepper/Gamepad_PS4BT`.
**Status:** Approved (with upstream fork fix added).

## Intent & Why

Harden the validated ATmega32U4 Pro Micro PS4 controller firmware so it can be flashed once and frozen while the STM32F103C8 Blue Pill rover is rewritten in embedded Rust. Specifically, eliminate the boot-time full-throttle runaway bug, replace silent I2C failures with real error tracking, fix the 128×32 OLED layout and `Wire` timeout clobber, and lock a framed, CRC-checked XBee wire contract that both AVR C++ and STM32 `no_std` Rust can parse cleanly.

## Goals, Non-Goals, Anti-Goals

- **Goals:**
  - Eliminate any possibility of sending non-failsafe commands on boot before live DS4 frames are proven.
  - Detect and count all I2C NACK, short-read, and bus-timeout errors from the Hobbytronics USB Host (`0x29`).
  - Smooth, deadzoned, symmetric stick mapping (`throttle` 0..1000 center 500; `steering` −500..+500 center 0).
  - Lock COBS framing (`0x00` delimiter) + IEEE 802.3 CRC-32 on `ControlPacket` in `shared/Protocol.h` with `static_assert` size checks.
  - Fit `DiagnosticView` cleanly inside the physical 0.91" 128×32 OLED (4 rows × 21 chars) without clipping, truncation, or clobbering `Wire.setWireTimeout(3000, true)`.
  - Host-test pure protocol/COBS/CRC/mapping/state-machine logic with `g++` and emit golden byte vectors for the STM32 Rust rover.
  - Fix the silent I2C error handling, missing bounds check, and uninitialized members in Gary's upstream `garykuepper/Gamepad_PS4BT` fork so it is not left broken for other projects.
- **Non-goals:**
  - Hobbytronics hardware `RST` pin auto-recovery (deferred in `docs/superpowers/specs/2026-05-23-controller-link-recovery.md`; can be wired during the upcoming breadboard build).
  - `TelemetryPacket` RX path or multi-page OLED views.
  - Changes to `rover-firmware/` logic (only keep `Protocol.h` source-compatible so `rover-firmware` still compiles).
  - Rewriting the controller in Rust.
- **Anti-goals:**
  - Never send `flags == 0` with unvalidated/zeroed stick values on boot or after an I2C failure.
  - Never silently ignore I2C errors or hang the USB CDC auto-reset path.
  - Never silently truncate display fields or write off-screen.

## Constraints

- Target MCU: SparkFun Pro Micro (ATmega32U4, 16 MHz, 5 V, 2.5 KB SRAM, 28 KB usable flash).
- Peripherals: Hobbytronics USB Host @ I2C `0x29` (14-byte register-0 report), 0.91" SSD1306 OLED @ I2C `0x3C` (`128×32`), XBee S2C on `Serial1` (`57600` 8-N-1).
- `Wire.setWireTimeout(3000, true)` must remain active after all peripheral `begin()` calls.
- `ControlPacket` must remain byte-identical across 8-bit AVR and 32-bit little-endian ARM Cortex-M3 (`#pragma pack(push, 1)`, 10 bytes).

## Approaches

1. **Approach 1 — Self-contained `PS4Interface` I2C + COBS-framed CRC-32 wire format *(Selected)*:**
   Replace the `garykuepper/Gamepad_PS4BT` fork with direct 14-byte `Wire` reads + decoding inside `PS4Interface`, fix boot/failsafe/mapping/OLED bugs, and lock COBS + IEEE CRC-32 framing in `shared/Protocol.h`.
   *Trade-off:* Drops the external Git dependency and updates the wire format now, so the Pro Micro is flashed once and frozen for the STM32 Rust transition.
2. **Approach 2 — Patch `Gamepad_PS4BT` fork + keep raw 10-byte `ControlPacket`:**
   Fix `get_data()` in the separate GitHub fork, re-pin in `platformio.ini`, and defer framing/CRC.
   *Trade-off:* Splits fixes across two repos and forces reopening/re-flashing the Pro Micro before Milestone 2.

*(Dropped: keeping `Gamepad_PS4BT` unpatched and wrapping it with `Wire.getWireTimeoutFlag()` — I2C NACKs do not set the timeout flag, leaving silent disconnects undetectable.)*

## Design

### 1. Wire Protocol (`shared/Protocol.h`)

- Keep `ControlPacket` at exactly 10 packed bytes (`throttle: u16`, `steering: i16`, `mode: u8`, `flags: u8`, `checksum: u32`) with `static_assert(sizeof(ControlPacket) == 10, ...)`.
- Add pure, dependency-free inline helpers (usable on AVR, STM32, and host `g++` tests):
  - `crc32(const uint8_t* data, size_t len)`: standard IEEE 802.3 CRC-32 (`0xEDB88320`, init `0xFFFFFFFF`, final XOR `0xFFFFFFFF`, bitwise loop — zero 1 KB LUT on AVR). Computed over the first 6 bytes (`offsetof(ControlPacket, checksum)`).
  - `cobsEncode(const uint8_t* src, size_t len, uint8_t* dst)` and `cobsDecode(...)`: encodes the 10-byte `ControlPacket` into 11 non-zero bytes followed by a single `0x00` frame delimiter (**12 bytes total on wire**, 240 B/s at 20 Hz on a 57600-baud link).
  - Helper `encodeControlFrame(const ControlPacket& pkt, uint8_t out[12])` sets `checksum`, COBS-encodes, appends `0x00`, and returns encoded length (`12`).

### 2. PS4 Input & Failsafe (`controller-firmware/include/PS4Interface.h`, `src/PS4Interface.cpp`)

- Drop `Gamepad_PS4BT` from `platformio.ini` `lib_deps`; define a plain `PS4Report` struct with the same 14-byte Hobbytronics fields (`l_joystick_x/y`, `r_joystick_x/y`, `accel_x/y`, `l2`, `r2`, d-pad, face/shoulder/system buttons, `tpad_x/y`, `battery`).
- `poll()` reads 14 bytes from register `0x00` at `0x29` with full error checking:
  - Clears `Wire.clearWireTimeoutFlag()`, checks `Wire.endTransmission() == 0`, `Wire.requestFrom() == 14`, and `!Wire.getWireTimeoutFlag()`, and drains any unexpected extra bytes without overflowing the 14-byte buffer.
  - Distinct status codes (`0x00` OK, `1..5` `endTransmission` error, `0xFD` short read, `0xFE` Wire timeout, `0xFF` never polled) and real `_errCount` incrementing.
- Live-link state machine (fixes boot full-throttle burst and stale cached reports):
  - Tracks `_hasPrevReport` (initially `false`) and `_everChanged` (initially `false`).
  - First valid 14-byte read stores `_prevRaw` only — does **not** mark `_everChanged`.
  - Subsequent valid reads compare all 14 bytes (`memcmp != 0`); on any change, update `_prevRaw`, set `_everChanged = true`, and stamp `_lastChangeMs = millis()`.
  - `connected()` is `true` iff `_lastStatus == 0x00 && _everChanged && (millis() - _lastChangeMs) <= kStaleMs` (`kStaleMs = 400`, 20 polls at 50 Hz — tolerates motionless desk pauses while staying <0.5 s failsafe).
- Stick mapping (pure helper, host-testable):
  - Symmetric deadzone `kDeadzone = 10` around `128`, rescaled smoothly from the deadzone edge (`0` inside band, ramping linearly from `±1` to `±500` at raw `0` / `255` with no step jump and full `0..1000` / `−500..+500` range).
  - Returns `throttle = 500`, `steering = 0` whenever `!connected()`.

### 3. 128×32 Diagnostic OLED (`controller-firmware/include/DiagnosticView.h`, `src/DiagnosticView.cpp`)

- `begin()` calls `_display.begin(SSD1306_SWITCHCAPVCC, kI2cAddr, true, false)` (`periphBegin = false`) so `Adafruit_SSD1306` does not re-run `Wire.begin()` or overwrite `Wire.setWireTimeout(3000, true)` with `25000 µs`.
- `main.cpp` stores `bool g_oledReady = view.begin();` and skips `view.render(...)` when `false`.
- 4-row × 21-char layout (`kWidth = 128`, `kHeight = 32`), every row bounded to `<= 21` chars in `char line[22]`:
  - Row 0: `PS4:OK BAT: 87% TX:20` (`PS4:FS` when failsafe active; `batPct` clamped `0..100`)
  - Row 1: `THR:0500 STR:+0000   ` (shows mapped packet output)
  - Row 2: `L:128,128 R:128,128` (raw `LX,LY` and `RX,RY`)
  - Row 3: `P:01234 E:000 S:00` (`txCount % 100000`, `errCount` clamped `999`, `lastStatus` hex)

### 4. Super-loop (`controller-firmware/src/main.cpp`)

- Initialize `g_lastTx` with `FAILSAFE_BIT` set (`{500, 0, 1, FAILSAFE_BIT, 0}`) so even a TX before the first poll is failsafed.
- Maintain 50 Hz PS4 poll, 20 Hz COBS-framed XBee TX, 1 Hz rolling TX rate, and 5 Hz OLED render.

### 5. Upstream Fork Fix (`garykuepper/Gamepad_PS4BT`)

- Keep `GridRunner` self-contained (zero external fork dependency), **and** independently fix `garykuepper/Gamepad_PS4BT` in a temporary clone (`~/tmp/gamepad-ps4bt-fix`):
  - Zero-initialize `_ps4_ic2` and all decoded fields in `Gamepad_PS4BT::Gamepad_PS4BT()`.
  - Define non-zero status codes (`PS4_OK = 0`, `PS4_ERR_TX = 1`, `PS4_ERR_SHORT_READ = 2`, `PS4_ERR_TIMEOUT = 3`).
  - Check `Wire.endTransmission()`, `Wire.requestFrom() == PS4_I2C_LEN`, bounds-check `i2c_index < PS4_I2C_LEN` (draining any stray bytes), and check `Wire.getWireTimeoutFlag()` under `#ifdef WIRE_HAS_TIMEOUT`, decoding only on a valid full read.

## Left to the Builder

- Extract pure decoding/mapping helpers so a host `g++` test binary exercises boot-silence, stale-cache rejection, all-14-byte change detection, deadzone continuity, COBS round-trip (including `0x00`-heavy payloads), and CRC-32 against standard test vectors (`"123456789" -> 0xCBF43926`).
- Clean up high/medium `clang-tidy` findings in the touched controller files and update stale controller notes in `AGENTS.md` (8 MHz / skeleton `PS4Interface`).
