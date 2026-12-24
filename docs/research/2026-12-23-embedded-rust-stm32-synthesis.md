# GridRunner Embedded Rust Rover — Verified Research Synthesis

Date: 2026-12-23
Scope: Transitioning the **GridRunner rover** (`STM32F103C8` Blue Pill) to `no_std` Rust while keeping the validated **controller** (`ATmega32U4` SparkFun Pro Micro + Hobbytronics PS4BT + SSD1306) untouched in C++ / PlatformIO.
Basis: 3 DeepThought `deep` research runs cross-checked against primary silicon manuals in `/home/flynn/gg-library` (`RM0008`, `DS5319`, `RM-MPU-9250A-00`, `SBOS547C`), official Rust books in `gg-library`, and `context7` (`embassy-rs/embassy`, `rust-embedded/embedded-hal-mock`).

---

## 1. Executive Verdict: STM32F103C8 Timer & Pin Reality Check

**Decisive finding:** The STM32F103C8 Blue Pill **cannot** simultaneously run 4× hardware quadrature encoders (`TIM1`–`TIM4`) **and** generate 4–8× independent motor/servo PWM outputs on-chip—regardless of whether the firmware is written in Rust or C++.

Why (verified against `RM0008` [`4c1b8ac272`] and `DS5319` [`1e54ce18e6`]):

- **Timer counter exhaustion:** Medium-density STM32F103C8 parts have exactly 4 timer counters (`TIM1`, `TIM2`, `TIM3`, `TIM4`). Hardware quadrature encoder mode consumes an entire timer's counting base (`TIMx_CNT`), leaving **zero** independent timer bases for 50 Hz steering servo PWM, drive-motor PWM, or an `embassy-stm32` hardware `time-driver-tim*`.
- **Hard 48-pin remap limits (`RM0008` Tables 43–45, `4c1b8ac272`):**
  - `TIM4` (`TIM4_REMAP = 0`): **permanently fixed** to `PB6`/`PB7`/`PB8`/`PB9` on 48-pin C8 packages (`TIM4_REMAP = 1` maps to `PD12`–`PD15`, which only exist on 100/144-pin high-density/XL/connectivity parts). This collides directly with default `I2C1` (`PB6`/`PB7`) and remapped `USART1` (`PB6`/`PB7`).
  - `TIM1` default CH1/CH2 (`PA8`/`PA9`) collides directly with default `USART1_TX` (`PA9`).
  - `TIM3` (`TIM3_REMAP = 00`) uses `PA6`/`PA7`/`PB0`/`PB1`; partial remap (`10`) uses `PB4`/`PB5`/`PB0`/`PB1`; full remap (`11`, `PC6`–`PC9`) is unavailable on 48-pin C8.
  - `TIM2` (`TIM2_REMAP = 00`) uses `PA0`/`PA1`/`PA2`/`PA3`; partial remap (`01`) moves CH1/CH2 to `PA15`/`PB3` (JTAG pins—requires SWJ-DP remap preserving SWD `PA13`/`PA14`).
  - `I2C1` remap moves `SCL`/`SDA` to `PB8`/`PB9`, avoiding `PB6`/`PB7` (still collides with `TIM4` CH3/CH4 if used for PWM, though safe if `TIM4` is strictly CH1/CH2 encoder).

### Architectural Options for GridRunner

| Option | How it resolves the timer shortage | Trade-off |
| :--- | :--- | :--- |
| **A. Keep Blue Pill + add external I2C PWM (e.g. PCA9685) & drop/relocate 1 encoder or USART** | Frees timer bases for encoders + Embassy time driver; drives all 4× 50 Hz steering servos (and RC-style micro-ESCs if chosen) off one cheap board | Still requires resolving `TIM1`/`USART1` (`PA9`) and `TIM4`/`I2C1` (`PB6`/`PB7`) pin conflicts + adds I2C bus traffic and failsafe-on-MCU-hang wiring (`OE` pull-up) |
| **B. Keep Blue Pill for Milestone 1–3 with 2× hardware encoders (1 left + 1 right) + on-chip PWM** | `TIM2` (left encoder) + `TIM3` (right encoder) + `TIM4` (motor or servo PWM) + `TIM1` (servo/motor PWM or Embassy time), matching `Odometry.h` (`encoderL` / `encoderR` in `Protocol.h`) | Zero new hardware; passes the safe-rover gate on existing Blue Pill; only needs external PWM if adding 4 independent servo channels later |
| **C. Upgrade rover MCU later (e.g. STM32F4 / STM32G4 / RP2040)** | Hardware FPU, ≥256 KB Flash, plenty of timers/DMA, clean pinout | Out of scope before passing the safe-rover gate per `~/SkyGrid/roadmap.md` |

**Recommended near-term path:** Use **Option B** (2 hardware encoders matching `Protocol.h`'s `encoderL`/`encoderR`, freeing timers for PWM + Embassy time) for Milestone 1 bring-up on the existing Blue Pill, and only add a PCA9685 (Option A) when all 4 steering servos + 4 drive channels are wired together.

### Blue Pill Hardware & Tooling Checks

- **64 KiB Flash / 20 KiB RAM ceiling:** Enforce a strict `64K` flash region in `memory.x` (`0x1FFFF7E0` reports `0x0040`). Never rely on undocumented upper 64 KiB on C8/clone silicon (some clones mirror the lower bank).
- **ST-Link V2 + `probe-rs` + `defmt`:** Wire `SWDIO`, `SWCLK`, `GND`, `3V3` ref, and **`NRST`** for connect-under-reset recovery. Measure actual linked ELF flash/RAM (`opt-level = "z"`, `lto = true`) with and without `defmt` rather than assuming budget; never pull `core::fmt` float formatting into a 64 KiB Blue Pill build.
- **Embassy time driver:** Do not blindly leave `time-driver-any` unchecked—pin the exact timer feature (`time-driver-tim*`) or confirm which timer Embassy claims so it never collides with an encoder/PWM timer, and use a `32_768` Hz tick rate (not 1 MHz) on 16-bit STM32 timers to avoid ~32 ms wrap hazards.

---

## 2. AI-Agent-First Verification Architecture

When AI agents write the firmware and the human debugs at the systems level, enforce a 5-rung verification ladder with explicit boundaries on what each rung proves:

```text
crates/
  gridrunner-core/     # #![cfg_attr(not(test), no_std)] — protocol framing/CRC32, failsafe FSM, mixing, calibration, filter
  gridrunner-drivers/  # embedded-hal 1.0 portable drivers (MPU-9250 raw I2C, INA226)
  rover-firmware/      # STM32F103C8 embassy-stm32 board wiring, pins, timers, DMA, tasks
```

| Rung | Tool / Command | What it proves | What it does NOT prove |
| :--- | :--- | :--- | :--- |
| 1. Core logic | `cargo test -p gridrunner-core --target x86_64-unknown-linux-gnu` | Framing/CRC32 parity with C++ controller, link-loss failsafe FSM, deadzones, mixing, filter math | Real registers, clocks, wiring |
| 2. Driver protocol | `embedded-hal-mock` (`eh1`, `embedded-hal-async`) | Exact I2C register read/write byte sequences, error propagation, `done()` checks | Electrical pull-ups, repeated-START silicon quirks |
| 3. Target build & lints | `cargo check --target thumbv7m-none-eabi` + `cargo clippy -- -D warnings` | Pin/timer/DMA ownership, 64 KiB link fit, zero `unwrap`/`expect`/`panic` in prod | Runtime timing or stack high-water |
| 4. Bounded emulation | Renode (`stm32f103x8`, not generic `stm32f103.repl`) | Boot/UART smoke tests within 64K/20K limits | Real RCC clock tree, ADC, exact F1 DMA/EXTI |
| 5. Bench tests (`tr0n`) | ST-Link V2 + `probe-rs` + `defmt` + scope/logic analyzer | Physical PWM, encoder counts, I2C ACK/repeated-START, startup safe state, link-loss stop | Unexercised fault combinations |

### Mandatory Workspace Guardrails for Agents

- Workspace `[workspace.lints.clippy]`: set `unwrap_used = "deny"`, `expect_used = "deny"`, `panic = "deny"` in production crates (allow in tests only via explicit Clippy test config if needed).
- Always inspect resolved Cargo features via `cargo tree -e features -i embassy-stm32 --target thumbv7m-none-eabi`—generic `docs.rs` builds `embassy-stm32` for `stm32h7rs55`, not `stm32f103c8`.
- **Context7 vs `docsrs-mcp`:** Context7 (already live on Encom) confirmed `/embassy-rs/embassy` (`stm32f103c8` feature, `I2c::new` / `new_blocking`, `Uart::new` / `read_until_idle`) and `/rust-embedded/embedded-hal-mock` (`eh1` default + `embedded-hal-async`), but can return closest indexed versions rather than exact `Cargo.lock` pins. If crate-version drift bites during implementation, adding read-only `docsrs-mcp` to the gateway gives `Cargo.lock`-exact `rustdoc` JSON lookup.
- Watch async cancellation carefully: never wrap shared-bus I2C/UART transfers in arbitrary `select` timeouts without verifying drop behavior on the physical bus.

---

## 3. MPU-9250 Raw I2C, Sensor Fusion & ROS 2 EKF Path

**Verified primary-source register map (`RM-MPU-9250A-00`, `6268b5468b`):**

- `WHO_AM_I`: register `0x75` (`117`) — verifies chip identity on boot.
- `SMPLRT_DIV`: register `0x19` (`25`); `CONFIG`: `0x1A` (`26`); `GYRO_CONFIG`: `0x1B` (`27`); `ACCEL_CONFIG`: `0x1C` (`28`); `ACCEL_CONFIG2`: `0x1D` (`29`).
- `PWR_MGMT_1`: register `0x6B` (`107`) — clear `SLEEP`, select PLL clock (`CLKSEL`).
- Burst measurement block: `0x3B` (`ACCEL_XOUT_H`) through `0x48` (`GYRO_ZOUT_L`) — **14 contiguous bytes** (accel XYZ, temp, gyro XYZ) read in a single I2C `write_read` (repeated START).
- **INA226 (`SBOS547C`, `d47ac326ae`):** 16 programmable I2C addresses via `A0`/`A1` starting at `0x40` (`0x40`–`0x43` cleanly cover 4 motors without collision against MPU-9250 `0x68`); register map at Table 7-1 (`0x00` Config, `0x01` Shunt Voltage, `0x02` Bus Voltage, `0x03` Power, `0x04` Current, `0x05` Calibration).

### Recommended Acquisition & Fusion Design

1. **Drop SparkFun's proprietary DMP blob.** Write a small (~100-line) `embedded-hal` 1.0 blocking I2C register driver (`I2c::new_blocking` or shared blocking bus) reading the 14-byte burst at 50–100 Hz. (The legacy `copterust/mpu9250` crate targets `embedded-hal` 0.2 and marks I2C experimental.)
2. **Transmit uncorrected raw counts + monotonic MCU timestamp + status flags** (and send boot gyro-bias calibration metadata separately) so downstream Stage 5 ROS 2 bags can replay and re-tune filters cleanly.
3. **Boot gyro bias calibration:** Hold stationary on boot, reject intervals with motion/gaps, average 3-axis gyro bias, and validate on an independent held-out stationary window. Never zero out stationary accelerometer axes (`+9.81 m/s²` gravity on +Z per ROS REP-145).
4. **Soft-float first, fixed-point only if measured necessary:** On 72 MHz Cortex-M3 (720,000 cycles per 10 ms at 100 Hz), start with a soft-float **Mahony** (or simple complementary) filter only if onboard tilt/heading hold is needed; benchmark actual cycles via DWT `CYCCNT` (wraps every `59.65 s` at 72 MHz) and release ELF map before introducing fixed-point complexity (and note Q1.30 vs Q0.31—fully fractional signed Q0.31 cannot represent `+1.0` exactly for an identity quaternion).
5. **Stage 5 ROS 2 `robot_localization` contract:** 6-axis accel+gyro yields gravity-aligned roll/pitch and **drifting relative yaw** (never absolute heading). On raw `/imu/data_raw`, set `orientation_covariance[0] = -1` (unavailable) and fuse **only yaw rate** (`imu0_config` index 11 = `true`, all others `false`) with `two_d_mode: true` alongside wheel odometry. Never feed both an onboard 6-axis yaw quaternion and the same raw gyro Z rate as independent measurements.

---

## 4. XBee S2C Wire Protocol & Controller Boundary

- **Controller stays C++ / PlatformIO:** ATmega32U4 (`8e8c81dd41`), Hobbytronics PS4BT (`8a245681bb`), SSD1306 (`d55f875357`), and XBee S2C (`c63e0cb1e5`) are already validated and locked in.
- **Wire upgrade needed on both sides before rover driving:** Replace raw unframed struct writes in `shared/Protocol.h` with a versioned framed packet (2-byte sync header or COBS + sequence counter + real CRC32) and a rover-side link-loss watchdog (~300 ms → `Failsafe` stop). Both AVR and Cortex-M3 are little-endian IEEE-754 float, and `57600 8N1` gives `5,760 B/s` max wire throughput (plenty for 20 Hz control + 10–50 Hz compact binary telemetry).

---

## 5. `gg-library` Reference Corpus (All 13 Items Indexed & Google-Embedded)

| `library_id` | Shelf / Type | Title | Role in GridRunner |
| :--- | :--- | :--- | :--- |
| `4c1b8ac272` | `Engineering/documents` | STM32F101xx/102xx/103xx/105xx/107xx Reference Manual (`RM0008`, 1,136 pp) | Timer remaps (Tables 43–45), encoder mode, DMA1 request table, I2C/USART registers |
| `1e54ce18e6` | `Engineering/documents` | STM32F103x8 / STM32F103xB Datasheet (`DS5319`, 114 pp) | 48-pin LQFP pinout, alternate functions, 5V-tolerant pin table, electrical specs |
| `d47ac326ae` | `Engineering/documents` | TI INA226 Datasheet (`SBOS547C`, 41 pp) | I2C addresses (`0x40`–`0x43`), Table 7-1 register map, shunt calibration math |
| `dc2c1d4f1b` | `Engineering/documents` | InvenSense MPU-9250 Product Specification (`PS-MPU-9250A-01`, 42 pp) | Electrical specs, axis orientation, sensitivity scales, I2C timing |
| `6268b5468b` | `Engineering/documents` | InvenSense MPU-9250 Register Map & Descriptions (`RM-MPU-9250A-00`, 55 pp) | `WHO_AM_I` (`0x75`), `PWR_MGMT_1` (`0x6B`), `SMPLRT_DIV` (`0x19`), `0x3B`–`0x48` burst map |
| `8e8c81dd41` | `Engineering/documents` | Microchip ATmega16U4 / ATmega32U4 Complete Datasheet (`7766`, 438 pp) | Pro Micro controller MCU reference (USART1, TWI/I2C, USB CDC) |
| `c63e0cb1e5` | `Engineering/documents` | Digi XBee / XBee-PRO S2C Zigbee RF Module User Guide (`90002002`, 349 pp) | Transparent vs API mode, `RO` packetization timeout, baud/flow control, RF link behavior |
| `d55f875357` | `Engineering/documents` | Solomon Systech SSD1306 Datasheet (65 pp) | Controller 0.91" I2C OLED driver reference |
| `8a245681bb` | `Engineering/documents` | Hobbytronics USB Host Controller Board (PS4 Bluetooth I2C) Reference | Archived `Gamepad_PS4BT` I2C byte layout & decode map (`0x29`) |
| `a444137d8e` | `Computer Science & AI/books` | *The Embedded Rust Book* | `no_std`, Cortex-M, peripheral singletons, concurrency |
| `948bbe0e73` | `Computer Science & AI/books` | *The Embassy Book* | Async executor, `embassy-stm32`, DMA, timers, UART/I2C patterns |
| `88f7fe3782` | `Computer Science & AI/books` | *The Embedonomicon* | `memory.x` linker scripts, vector tables, startup code |
| `fcebce9c27` | `Computer Science & AI/books` | *The Rust Programming Language* | Core Rust ownership, lifetimes, traits, `enum`/`Result` |

---

## 6. Research Run Provenance, Billing & Disclosed Gaps

All 3 DeepThought runs executed on 2026-12-23/24 (`workflow: deepthought-v1`, `execution_mode: plain`, `claim_check: not_run`, `library: disabled` during search; all hardware claims independently cross-checked above):

- **Job 1 (`20261224-060542-de66f16b`, STM32F103 + Embassy):** `exit 0`, `37` searches, `198` pages; `$0.48` known total (`<$0.001` measured + `$0.418` flat-rate estimated LLM + `$0.064` search/reader fees; additional spend unknown: `router_overlap_ambiguous`).
- **Job 2 (`20261224-060543-fdcfe9de`, Agent Rust Verification):** `exit 0`, `37` searches, `163` pages; `$0.46` known total (`<$0.001` measured + `$0.401` flat-rate estimated LLM + `$0.059` search/reader fees; additional spend unknown: `router_overlap_ambiguous`).
- **Job 3 (`20261224-060543-85ff634c`, MPU-9250 + Fusion):** `exit 0`, `37` searches, `153` pages; `$0.46` known total (`<$0.001` measured + `$0.405` flat-rate estimated LLM + `$0.058` search/reader fees; additional spend unknown: `router_overlap_ambiguous`).

**Open items to verify on real hardware (`tr0n` + ST-Link V2) before freezing PCB/wiring:**

1. Exact motor driver choice (`DRV8871` 2-pin vs micro-ESC 1-pin) and whether steering servos move to an external I2C PCA9685.
2. Exact STM32F103C8 `DMA1` channel mapping from `RM0008` for `USART1` TX/RX (+ `I2C1` if async) and pinned `embassy-stm32` version.
3. Measured release ELF flash/RAM footprint and DWT `CYCCNT` filter timing on the physical Blue Pill.
4. Hobbytronics PS4BT archived product page was 404 on `hobbytronics.co.uk`; library record `8a245681bb` preserves the complete `Gamepad_PS4BT` I2C byte-map/implementation and pairs with `docs/superpowers/specs/2026-05-23-controller-link-recovery.md`.
