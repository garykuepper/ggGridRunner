# Controller Firmware Hardening, Wire Protocol Lock & Gamepad_PS4BT Fork Fix Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Eliminate the boot-time full-throttle runaway bug, silence-masking I2C errors, 128×32 OLED clipping/truncation, and `Wire` timeout clobber in `controller-firmware/`, lock a COBS-framed IEEE CRC-32 wire format in `shared/Protocol.h` ready for the STM32 Rust rover, and fix the same I2C/bounds bugs in `garykuepper/Gamepad_PS4BT`.

**Architecture:** Extract pure, Arduino-free C++ logic for wire framing/CRC (`shared/Protocol.h`), Hobbytronics 14-byte decoding/stick mapping/link tracking (`controller-firmware/include/PS4Logic.h`), and 4-row 128×32 OLED formatting (`controller-firmware/include/DiagnosticFormat.h`) so every safety invariant is verified natively with host `g++` unit tests. Keep `PS4Interface`, `DiagnosticView`, and `main.cpp` as thin hardware wrappers verified with PlatformIO (`uvx --from platformio pio run` and `pio check --fail-on-defect high`) on both `controller-firmware` and `rover-firmware`, then patch and compile-verify the separate `garykuepper/Gamepad_PS4BT` repo in `~/tmp/gamepad-ps4bt-fix`.

**Tech Stack:** C++17 (AVR Arduino / PlatformIO `sparkfun_promicro16` + host `g++` unit tests), `Adafruit_SSD1306`, `Wire`, `uvx --from platformio pio`, `gh` / `git`.

**Spec:** `/home/flynn/SkyGrid/GridRunner/docs/superpowers/specs/2026-12-23-controller-hardening-design.md`

## Global Constraints

- Target controller MCU: SparkFun Pro Micro (`ATmega32U4`, 16 MHz, 5 V, 2.5 KB SRAM, 28 KB flash); `controller-firmware/platformio.ini` env `sparkfun_promicro16`.
- `ControlPacket` stays `#pragma pack(push, 1)` at exactly 10 bytes (`throttle: uint16_t`, `steering: int16_t`, `mode: uint8_t`, `flags: uint8_t`, `checksum: uint32_t`), byte-identical on 8-bit AVR and 32-bit little-endian ARM Cortex-M3.
- CRC-32 is IEEE 802.3 (`0xEDB88320` reflected polynomial, init `0xFFFFFFFF`, final XOR `0xFFFFFFFF`, bitwise loop — no 1 KB lookup table on AVR) computed over bytes `0..5` (`offsetof(ControlPacket, checksum)`).
- Wire framing is COBS with trailing `0x00` delimiter (`12` bytes on wire for a 10-byte `ControlPacket`).
- `Wire.setWireTimeout(3000, true)` must remain active after all `begin()` calls (`Adafruit_SSD1306::begin()` must pass `periphBegin = false`).
- `DiagnosticView` targets the physical `128×32` 0.91" OLED (4 rows × 21 chars max at 6×8 font); zero clipping, zero `snprintf` truncation.
- `rover-firmware` must remain source-compatible and continue passing `pio run` and `pio check --fail-on-defect high`.
- Follow Google C++ Style (2-space indent, 100-col limit) and pass `pio check --fail-on-defect high` on both firmwares.
- Do not commit or push `GridRunner` changes or push the `Gamepad_PS4BT` fork until Gary explicitly asks (stage/verify locally, report exact status).

## Review Focus

- **COBS payloads packed with `0x00` bytes and malformed frames** — leading/trailing/consecutive zeros and all-zero payloads must encode with zero internal `0x00` bytes and round-trip cleanly; empty frames, overrun code bytes, and mismatched lengths must be rejected without out-of-bounds reads (pinned in Task 1, Step 1).
- **Boot-time I2C silence and dead cached Hobbytronics reports** — at `t = 0..500 ms` with NACK/timeout OR identical non-zero cached reports from boot, `connected()` must stay `false`, `failsafeActive()` `true`, `throttle()` `500`, `steering()` `0`, and `flags` have `FAILSAFE_BIT` set (pinned in Task 2, Step 1).
- **`millis()` 32-bit unsigned rollover (`0xFFFFFF00 -> 0x00000100`)** — live changing reports stay connected across rollover, and stale reports past `400 ms` engage failsafe cleanly across rollover (pinned in Task 2, Step 1).
- **Desk-still controller vs real disconnect / single I2C error** — any 1-byte change anywhere in the 14-byte report keeps the link alive; 14 identical bytes for `> 400 ms` trips failsafe; any I2C error trips failsafe immediately even within `400 ms` (pinned in Task 2, Step 1).
- **128×32 OLED extreme-value formatting & `Wire` timeout preservation** — `battery = 255`, `txCount = 999999`, `errCount = 999999`, `throttle = 1000`, `steering = -500`, `lastStatus = 0xFE` must all fit in `<= 21` chars per row across exactly 4 rows, and `DiagnosticView::begin()` must pass `periphBegin = false` (pinned in Task 3, Steps 1 & 3).

---

### Task 1: Wire Protocol — IEEE CRC-32, COBS Framing & Golden Test Vectors

**Files:**
- Modify: `shared/Protocol.h`
- Create: `controller-firmware/test_host/test_protocol.cpp`

**Interfaces:**
- Consumes: `<stddef.h>`, `<stdint.h>`, `<string.h>`
- Produces (in `shared/Protocol.h`, `namespace protocol` under `#ifdef __cplusplus` so C headers stay clean):
  - `static_assert(sizeof(ControlPacket) == 10, "ControlPacket must be 10 bytes");`
  - `constexpr size_t kControlFrameSize = sizeof(ControlPacket) + 2;` (`12`)
  - `inline uint32_t crc32(const uint8_t* data, size_t len)`
  - `inline uint32_t computeControlChecksum(const ControlPacket& pkt)`
  - `inline size_t cobsEncode(const uint8_t* src, size_t len, uint8_t* dst)` (writes `len + 1` non-zero bytes for `len <= 254`, does **not** append `0x00`)
  - `inline size_t cobsDecode(const uint8_t* src, size_t len, uint8_t* dst, size_t dstCap)` (returns decoded length, or `0` on malformed input/overflow)
  - `inline size_t encodeControlFrame(ControlPacket pkt, uint8_t out[kControlFrameSize])` (populates `pkt.checksum`, COBS-encodes, appends `0x00`, returns `12`)
  - `inline bool decodeControlFrame(const uint8_t* frame, size_t len, ControlPacket& out)` (accepts frame with or without trailing `0x00`, COBS-decodes, verifies length `== 10` and CRC-32 match)

- [ ] **Step 1: Write failing host unit test `controller-firmware/test_host/test_protocol.cpp`**

Create `controller-firmware/test_host/test_protocol.cpp` asserting:
1. `sizeof(ControlPacket) == 10` and `offsetof(ControlPacket, checksum) == 6`.
2. `protocol::crc32("123456789", 9) == 0xCBF43926u` (standard IEEE 802.3 vector) and `protocol::crc32(nullptr, 0) == 0x00000000u`.
3. `protocol::cobsEncode` / `cobsDecode` round-trip on: all-zero 10-byte buffer (`{0..0}` -> no interior zeros, decodes back to 10 zeros), leading+trailing zeros (`{0, 1, 2, 0}`), consecutive zeros (`{1, 0, 0, 2}`), and no-zero 10-byte buffer (`{1..10}`).
4. Malformed `cobsDecode` inputs return `0`: empty input (`len == 0`), embedded `0x00`, code byte jumping past `len`, and `dstCap` smaller than decoded length (Review Focus #1).
5. `encodeControlFrame` / `decodeControlFrame` round-trip for failsafe neutral `{500, 0, 1, FAILSAFE_BIT, 0}` and active command `{1000, -500, 1, 0, 0}`: verifies encoded length is `12`, bytes `0..10` are non-zero, byte `11` is `0x00`, decoded fields match, and flipping any single bit in bytes `0..10` causes `decodeControlFrame` to return `false`.
6. Prints the two 12-byte golden frames in hex (for reuse in STM32 Rust unit tests).

- [ ] **Step 2: Run host test to verify it fails**

Run: `g++ -std=c++17 -Wall -Wextra -Werror -I shared controller-firmware/test_host/test_protocol.cpp -o /tmp/test_protocol && /tmp/test_protocol`
Expected: FAIL (compile error: `namespace protocol` / functions not declared).

- [ ] **Step 3: Implement CRC-32 & COBS helpers in `shared/Protocol.h`**

Add `static_assert(sizeof(ControlPacket) == 10, ...)` and `namespace protocol` inline implementations of `crc32`, `computeControlChecksum`, `cobsEncode`, `cobsDecode`, `encodeControlFrame`, and `decodeControlFrame` inside `#ifdef __cplusplus` in `shared/Protocol.h`. Keep `ControlPacket` and `TelemetryPacket` struct fields and `#define FAILSAFE_BIT 0x01` untouched for full source compatibility with `rover-firmware/`.

- [ ] **Step 4: Run host test and verify `rover-firmware` still compiles**

Run:
```bash
g++ -std=c++17 -Wall -Wextra -Werror -I shared controller-firmware/test_host/test_protocol.cpp -o /tmp/test_protocol && /tmp/test_protocol
uvx --from platformio pio run -d rover-firmware
```
Expected: Host test prints PASS + golden hex vectors (exit 0); `rover-firmware` builds cleanly (exit 0).

---

### Task 2: Self-Contained `PS4Interface` — Direct I2C, Live-Link State Machine & Smooth Mapping

**Files:**
- Create: `controller-firmware/include/PS4Logic.h`
- Modify: `controller-firmware/include/PS4Interface.h`
- Modify: `controller-firmware/src/PS4Interface.cpp`
- Modify: `controller-firmware/platformio.ini`
- Create: `controller-firmware/test_host/test_ps4_logic.cpp`

**Interfaces:**
- Consumes: `shared/Protocol.h` (`FAILSAFE_BIT`), `<Wire.h>` (in `PS4Interface.cpp` only)
- Produces:
  - In `controller-firmware/include/PS4Logic.h` (pure C++, zero Arduino headers):
    - `constexpr uint8_t kPS4ReportLen = 14;`
    - `constexpr uint8_t kPS4StatusOk = 0x00;`, `kPS4StatusShortRead = 0xFD;`, `kPS4StatusTimeout = 0xFE;`, `kPS4StatusUnpolled = 0xFF;`
    - `struct PS4Report` with fields matching Hobbytronics 14-byte layout (`l_joystick_x`, `l_joystick_y`, `r_joystick_x`, `r_joystick_y`, `accel_x`, `accel_y`, `l2`, `r2`, `button_left/down/right/up`, `button_square/x/circle/triangle`, `button_l1/r1/l2/r2/share/options/l3/r3`, `button_ps4/tpad`, `tpad_x`, `tpad_y`, `battery`, all zero-initialized).
    - `inline void decodePS4Report(const uint8_t raw[kPS4ReportLen], PS4Report& out)` (exact Hobbytronics bit/hat mapping: d-pad nibble `0..7` where `0=N,1=NE,2=E,3=SE,4=S,5=SW,6=W,7=NW,8=neutral`).
    - `inline int16_t mapAxisSigned500(uint8_t raw, uint8_t deadzone)` (returns `0` when `|raw - 128| <= deadzone`; smoothly rescales `(128 + deadzone + 1 .. 255)` -> `+1..+500` and `(0 .. 128 - deadzone - 1)` -> `-500..-1`).
    - `inline uint16_t mapThrottle(uint8_t rawLeftY, uint8_t deadzone)` (`500 - mapAxisSigned500(rawLeftY, deadzone)`, clamped `0..1000`).
    - `class PS4LinkTracker`: constructor `(uint32_t staleMs = 400)`; `void onValidReport(const uint8_t raw[kPS4ReportLen], uint32_t nowMs)`; `void onError(uint8_t status)`; `bool connected(uint32_t nowMs) const`; `uint8_t lastStatus() const`; `uint32_t okCount() const`; `uint32_t errCount() const`.
  - In `controller-firmware/include/PS4Interface.h`:
    - `kDefaultAddr = 0x29`, `kDeadzone = 10`, `kStaleMs = 400`.
    - `void begin()`, `bool poll()`, `bool connected() const`, `bool failsafeActive() const`, `uint16_t throttle() const`, `int16_t steering() const`, `const PS4Report& raw() const`, `uint8_t lastStatus() const`, `uint32_t okCount() const`, `uint32_t errCount() const`.

- [ ] **Step 1: Write failing host unit test `controller-firmware/test_host/test_ps4_logic.cpp`**

Create `controller-firmware/test_host/test_ps4_logic.cpp` asserting:
1. **Report decode:** D-pad hat values `0..8` map to exact N/NE/E/SE/S/SW/W/NW/none booleans; face/shoulder/system button bits in bytes `8..10`, sticks/accel/triggers in `0..7`, touchpad/battery in `11..13`.
2. **Smooth symmetric mapping:**
   - Inside deadzone (`118..138` for `band=10`): `mapAxisSigned500 == 0`, `mapThrottle == 500`.
   - Just outside deadzone (`139` -> `+4`, `117` -> `-4`; no ±42 jump).
   - Full rails: `mapAxisSigned500(0, 10) == -500`, `mapAxisSigned500(255, 10) == +500`, `mapThrottle(0, 10) == 1000`, `mapThrottle(255, 10) == 0`.
3. **Boot silence & dead cached report (Review Focus #2):**
   - Fresh `PS4LinkTracker(400)`: `connected(0) == false`, `connected(20) == false`, `lastStatus() == 0xFF`.
   - After `onError(2)` at `t = 20`: `connected(20) == false`, `errCount() == 1`.
   - After 10 identical non-zero cached reports from `t = 20..200`: `connected(t) == false` on every tick (never unlocks on 1st report alone!).
   - After a 2nd *distinct* report at `t = 40`: `connected(40) == true`, `okCount()` incremented.
4. **Desk-still 14-byte change vs stale timeout & immediate I2C error (Review Focus #4):**
   - Changing only byte `13` (or stick/button byte) with identical `accel_x`/`accel_y` keeps `connected()` `true`.
   - Identical 14-byte reports for `400 ms` stay connected at `delta == 400`, trip to `false` at `delta == 401`.
   - Calling `onError(0xFD)` immediately after a live report forces `connected()` to `false` on the very same tick.
5. **`millis()` 32-bit unsigned rollover (Review Focus #3):**
   - Distinct reports at `0xFFFFFF00u` and `0xFFFFFF64u` -> `connected(0x00000050u) == true` (elapsed `0xEC = 236 ms <= 400`), and `connected(0x00000100u) == false` (elapsed `0x19C = 412 ms > 400`).

- [ ] **Step 2: Run host test to verify it fails**

Run: `g++ -std=c++17 -Wall -Wextra -Werror -I controller-firmware/include controller-firmware/test_host/test_ps4_logic.cpp -o /tmp/test_ps4_logic && /tmp/test_ps4_logic`
Expected: FAIL (missing `PS4Logic.h`).

- [ ] **Step 3: Implement `PS4Logic.h`, rewrite `PS4Interface.h` / `PS4Interface.cpp`, and drop `Gamepad_PS4BT` from `platformio.ini`**

- Implement `PS4Logic.h` per the interface above.
- Rewrite `PS4Interface.h` and `PS4Interface.cpp` to wrap `Wire` + `PS4LinkTracker` + `PS4Report`:
  - `begin()`: `Wire.begin(); Wire.setWireTimeout(3000, true);`
  - `poll()`: `Wire.clearWireTimeoutFlag(); Wire.beginTransmission(_i2cAddr); Wire.write(0); uint8_t txErr = Wire.endTransmission();` — fail with `kPS4StatusTimeout` if `Wire.getWireTimeoutFlag()` or `txErr` if non-zero. Otherwise `Wire.requestFrom(_i2cAddr, kPS4ReportLen);`, read up to `kPS4ReportLen` bytes into `raw[14]` while draining any stray bytes (`while (Wire.available()) { uint8_t b = Wire.read(); if (idx < kPS4ReportLen) raw[idx++] = b; }`), fail with `kPS4StatusTimeout` or `kPS4StatusShortRead` if timed out or `idx != kPS4ReportLen`, else `decodePS4Report(raw, _report)` and `_tracker.onValidReport(raw, millis())`.
- Remove the `Gamepad_PS4BT` git URL line from `controller-firmware/platformio.ini`.

- [ ] **Step 4: Run host test to verify it passes**

Run: `g++ -std=c++17 -Wall -Wextra -Werror -I controller-firmware/include controller-firmware/test_host/test_ps4_logic.cpp -o /tmp/test_ps4_logic && /tmp/test_ps4_logic`
Expected: PASS (exit 0).

---

### Task 3: 128×32 `DiagnosticView`, Hardened `main.cpp`, Build/Lint Verification & Doc Sync

**Files:**
- Create: `controller-firmware/include/DiagnosticFormat.h`
- Modify: `controller-firmware/include/DiagnosticView.h`
- Modify: `controller-firmware/src/DiagnosticView.cpp`
- Modify: `controller-firmware/src/main.cpp`
- Create: `controller-firmware/test_host/test_diagnostic_format.cpp`
- Modify: `AGENTS.md`

**Interfaces:**
- Consumes: `shared/Protocol.h` (`ControlPacket`, `FAILSAFE_BIT`, `protocol::kControlFrameSize`, `protocol::encodeControlFrame`), `PS4Interface.h`, `PS4Logic.h` (`PS4Report`)
- Produces:
  - In `controller-firmware/include/DiagnosticFormat.h` (pure C++, zero Arduino headers):
    - `constexpr size_t kOledRows = 4;`, `constexpr size_t kOledCols = 21;`
    - `struct DiagnosticSnapshot { bool connected; uint8_t lastStatus; uint32_t errCount; uint8_t battery; uint8_t lx, ly, rx, ry; uint16_t throttle; int16_t steering; uint32_t txCount; uint16_t txRateHz; };`
    - `inline void formatDiagnosticLines(const DiagnosticSnapshot& snap, char out[kOledRows][kOledCols + 1])` producing:
      - Row 0: `"PS4:%s BAT:%3u%% TX:%02u"` (`"OK"` or `"FS"`, `batPct` clamped `0..100`, `txRateHz` clamped `0..99`)
      - Row 1: `"THR:%04u STR:%+05d"`
      - Row 2: `"L:%03u,%03u R:%03u,%03u"`
      - Row 3: `"P:%05lu E:%03lu S:%02X"` (`txCount % 100000UL`, `errCount` clamped to `999UL`, `lastStatus`)

- [ ] **Step 1: Write failing host unit test `controller-firmware/test_host/test_diagnostic_format.cpp`**

Create `controller-firmware/test_host/test_diagnostic_format.cpp` asserting (Review Focus #5):
1. Normal connected snapshot (`connected=true, battery=222, txRateHz=20, throttle=500, steering=0, lx=128, ly=128, rx=128, ry=128, txCount=1234, errCount=0, lastStatus=0x00`):
   - Row 0 == `"PS4:OK BAT: 87% TX:20"`
   - Row 1 == `"THR:0500 STR:+0000"`
   - Row 2 == `"L:128,128 R:128,128"`
   - Row 3 == `"P:01234 E:000 S:00"`
2. Extreme/failsafe snapshot (`connected=false, battery=255, txRateHz=150, throttle=1000, steering=-500, lx=255, ly=255, rx=255, ry=255, txCount=1234567, errCount=99999, lastStatus=0xFE`):
   - Every row has `strlen(out[r]) <= 21` and exact values (`"PS4:FS BAT:100% TX:99"`, `"THR:1000 STR:-0500"`, `"L:255,255 R:255,255"`, `"P:34567 E:999 S:FE"`).

- [ ] **Step 2: Run host test to verify it fails**

Run: `g++ -std=c++17 -Wall -Wextra -Werror -I controller-firmware/include controller-firmware/test_host/test_diagnostic_format.cpp -o /tmp/test_diag && /tmp/test_diag`
Expected: FAIL (missing `DiagnosticFormat.h`).

- [ ] **Step 3: Implement `DiagnosticFormat.h`, update `DiagnosticView.{h,cpp}`, `main.cpp`, and `AGENTS.md`**

- Implement `DiagnosticFormat.h`.
- Update `DiagnosticView::begin()` to call `_display.begin(SSD1306_SWITCHCAPVCC, kI2cAddr, true, false)` (`periphBegin = false` so `Wire.setWireTimeout(3000, true)` is preserved).
- Update `DiagnosticView::render(...)` (drop unused `uptimeMs` parameter or keep signature clean and update `main.cpp`) to build a `DiagnosticSnapshot`, call `formatDiagnosticLines()`, and print the 4 rows.
- Update `controller-firmware/src/main.cpp`:
  - Initialize `g_lastTx = {500, 0, 1, FAILSAFE_BIT, 0}` and compute initial checksum in `buildControlPacket()`.
  - Track `static bool g_oledReady = false;`, set in `setup()` from `view.begin()`, and guard `view.render(...)` in `loop()` with `if (g_oledReady)`.
  - In the 20 Hz TX block, call `uint8_t frame[protocol::kControlFrameSize]; size_t n = protocol::encodeControlFrame(g_lastTx, frame); Serial1.write(frame, n);`.
- Update `AGENTS.md` controller notes: `ATmega32U4 (AVR, 16MHz)`, `PS4Interface` (self-contained 14-byte I2C + live-link failsafe), `DiagnosticView` (128×32 OLED, 4 rows), and note COBS + CRC-32 framing on `ControlPacket`.

- [ ] **Step 4: Run all host tests + full PlatformIO builds and `clang-tidy` checks**

Run:
```bash
g++ -std=c++17 -Wall -Wextra -Werror -I shared controller-firmware/test_host/test_protocol.cpp -o /tmp/test_protocol && /tmp/test_protocol
g++ -std=c++17 -Wall -Wextra -Werror -I controller-firmware/include controller-firmware/test_host/test_ps4_logic.cpp -o /tmp/test_ps4_logic && /tmp/test_ps4_logic
g++ -std=c++17 -Wall -Wextra -Werror -I controller-firmware/include controller-firmware/test_host/test_diagnostic_format.cpp -o /tmp/test_diag && /tmp/test_diag
uvx --from platformio pio run -d controller-firmware
uvx --from platformio pio run -d rover-firmware
uvx --from platformio pio check -d controller-firmware --fail-on-defect high
uvx --from platformio pio check -d rover-firmware --fail-on-defect high
```
Expected: All 3 host test binaries PASS (exit 0), both PlatformIO builds succeed (controller flash < 85%, RAM < 80%), and both `pio check --fail-on-defect high` commands exit 0.

---

### Task 4: Fix Upstream Fork `garykuepper/Gamepad_PS4BT`

**Files (outside `GridRunner`, in `~/tmp/gamepad-ps4bt-fix`):**
- Modify: `~/tmp/gamepad-ps4bt-fix/gamepad_ps4bt.h`
- Modify: `~/tmp/gamepad-ps4bt-fix/gamepad_ps4bt.cpp`

**Interfaces:**
- Preserves existing `Gamepad_PS4BT` public fields and method names (`get_data()`, `decode_data()`, `PS4_OK = 0`).
- Adds error return codes: `PS4_ERR_TX 1`, `PS4_ERR_SHORT_READ 2`, `PS4_ERR_TIMEOUT 3`.

- [ ] **Step 1: Clone `garykuepper/Gamepad_PS4BT` into `~/tmp/gamepad-ps4bt-fix`**

Run: `rm -rf ~/tmp/gamepad-ps4bt-fix && gh repo clone garykuepper/Gamepad_PS4BT ~/tmp/gamepad-ps4bt-fix`
Expected: Clean clone on default branch at commit `38417302a9a2942cff773d7ff13c84c65fbdc8e6`.

- [ ] **Step 2: Patch `gamepad_ps4bt.h` and `gamepad_ps4bt.cpp`**

- In `gamepad_ps4bt.h`: define `PS4_ERR_TX 1`, `PS4_ERR_SHORT_READ 2`, `PS4_ERR_TIMEOUT 3` alongside `PS4_OK 0`.
- In `gamepad_ps4bt.cpp`:
  - Zero-initialize all decoded fields and `_ps4_ic2` (`memset`) in `Gamepad_PS4BT::Gamepad_PS4BT(uint8_t i2c_addr)`.
  - In `get_data()`:
    - Under `#ifdef WIRE_HAS_TIMEOUT`, call `Wire.clearWireTimeoutFlag();`.
    - Check `uint8_t txStatus = Wire.endTransmission();` — if timeout flag set return `PS4_ERR_TIMEOUT`; if `txStatus != 0` return `PS4_ERR_TX`.
    - Call `uint8_t received = Wire.requestFrom(_i2c_addr, static_cast<uint8_t>(PS4_I2C_LEN));` and read loop with bounds guard `if (i2c_index < PS4_I2C_LEN) _ps4_ic2[i2c_index++] = b;` (draining any extra bytes).
    - Under `#ifdef WIRE_HAS_TIMEOUT`, if `Wire.getWireTimeoutFlag()` return `PS4_ERR_TIMEOUT`.
    - If `received != PS4_I2C_LEN || i2c_index != PS4_I2C_LEN`, return `PS4_ERR_SHORT_READ` without calling `decode_data()`.
    - Otherwise call `decode_data()` and return `PS4_OK`.

- [ ] **Step 3: Compile-verify the patched fork for AVR (`sparkfun_promicro16`)**

Run a minimal PlatformIO build in `~/tmp/gamepad-ps4bt-fix` (or `uvx --from platformio pio ci --lib=~/tmp/gamepad-ps4bt-fix --board=sparkfun_promicro16 ...`) to prove zero warnings/errors on Arduino AVR, then remove any temporary build folder.
Expected: Exit 0 with clean AVR compile.

- [ ] **Step 4: Review diff and hold commit/push for Gary's confirmation**

Run: `git -C ~/tmp/gamepad-ps4bt-fix diff`
Expected: Clean, minimal diff fixing I2C error reporting, timeout handling, bounds check, and zero-initialization. Report both `GridRunner` status and `~/tmp/gamepad-ps4bt-fix` diff so Gary can approve committing/pushing.
