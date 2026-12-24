# AGENTS.md

This file provides guidance and project context for AI agents working with code in this repository.

## Project Overview

The **GridRunner** project is a modular, object-oriented C++ monorepo consisting of two main firmware components that communicate over an XBee serial radio link using a custom binary-safe protocol:

- **Rover (`rover-firmware/`)**: Targets an **STM32F103C8 ("Blue Pill", ARM Cortex-M3)**. Responsible for motor control (PWM), sensor data collection (MPU-9250 IMU, VL53L0X ToF, BME280 Environment), and broadcasting telemetry at 10Hz.
- **Controller (`controller-firmware/`)**: Targets an **Arduino Pro Micro (ATmega32U4, 16MHz)**. Interfaces with a PS4 DualShock 4 gamepad (via Hobbytronics USB Host adapter over I2C) and displays real-time telemetry on an SSD1306 OLED dashboard. Sends control commands at 20Hz.
- **Shared (`shared/`)**: Header-only protocol included by both firmwares via `-I ../shared` in each `platformio.ini`. Defines `ControlPacket` and `TelemetryPacket` structs.

Part of the SkyGrid drone projects (ground → one drone → many drones).
Cross-project priorities and gates live in `~/SkyGrid/PLAN.md`: link to
it, don't copy from it.

## Architecture & Technology Stack

- **Language**: C++ (Arduino framework)
- **Build System**: PlatformIO
- **MCU 1 (Rover)**: STM32F103C8 (ARM Cortex-M3)
- **MCU 2 (Controller)**: ATmega32U4 (AVR, 16MHz)
- **Communication**: XBee Serial (57600 baud), I2C for local peripherals.
- **Key Libraries**:
  - SparkFun MPU-9250 DMP (IMU)
  - Adafruit VL53L0X (ToF)
  - Adafruit BME280 (Environmental)
  - Adafruit SSD1306 & GFX (OLED Display)

### Communication Protocol (`shared/Protocol.h`)

Two `#pragma pack(1)` structs ensure identical byte layout on both the 8-bit AVR and 32-bit STM32 architectures:

- **`ControlPacket`** (Controller → Rover): throttle (0–1000, center 500), steering (−500–500), mode, flags (`FAILSAFE_BIT = 0x01`), IEEE 802.3 CRC-32; sent COBS-framed with trailing `0x00` delimiter (12 bytes on wire).
- **`TelemetryPacket`** (Rover → Controller): battery voltage, IMU roll/pitch/yaw, encoder counts, temperature, pressure, ToF distance, CRC32.

Any change to these structs must maintain alignment compatibility across both architectures.

### Rover Class Responsibilities

| Class | Responsibility |
|---|---|
| `Drivetrain` | PWM output to 4 motors (FL/FR/RL/RR); simple throttle+steering mixing |
| `HeadingSystem` | MPU-9250 DMP at 10Hz; produces stable Euler angles via FIFO |
| `Odometry` | STM32 hardware-timer encoder counting — **currently incomplete** |

### Controller Class Responsibilities

| Class | Responsibility |
|---|---|
| `PS4Interface` | Self-contained 14-byte I2C reader for Hobbytronics USB Host (addr 0x29) with error checking, live-link failsafe, and smooth deadzoned stick mapping (`PS4Logic.h`) |
| `DiagnosticView` | SSD1306 128×32 OLED (4 rows × 21 chars); renders PS4 link/failsafe, battery, mapped throttle/steering, raw sticks, and TX/I2C counters (`DiagnosticFormat.h`) |

## Build and Verification Commands

Run these commands from the project root.

```powershell
# Build Rover firmware
pio run -d rover-firmware

# Build Controller firmware
pio run -d controller-firmware

# Static analysis (clang-tidy) — fails on high-severity defects
pio check -d rover-firmware --fail-on-defect high
pio check -d controller-firmware --fail-on-defect high

# Clean build artifacts
pio run -d rover-firmware --target clean
pio run -d controller-firmware --target clean

# Upload to hardware (ST-Link / Serial)
pio run -d rover-firmware --target upload
pio run -d controller-firmware --target upload
```

*Note: There is no automated unit test suite; hardware validation is conducted on-device.*

## Development Conventions

- **Reference library**: Papers, standards and textbooks live in gg-library, not in this repo. Find them with the `gg-library` skill or `research library`, cite by `library_id` and exact source, and disclose gaps. Keep no source files here, only annotations.
- **CAD, schematics & diagrams**: Mechanical CAD (Onshape + local Python 3.12 `Build123d` in `cad/`), electrical schematics (`KiCad 9 CLI` Docker wrapper at `~/.local/bin/kicad-cli`), wiring harnesses (`WireViz` in `hardware/wiring/`), and `draw.io` MCP boundaries are documented in `docs/cad-workflow.md`.
- **Code Style**: Google C++ Style (2-space indent, 100-column limit) enforced via `.clang-format`.
- **Naming**:
  - `PascalCase` for Classes (e.g., `Drivetrain`, `HeadingSystem`).
  - `camelCase` for methods and variables (e.g., `getLeftTicks()`, `txPacket`).
  - `snake_case` for filenames (e.g., `main.cpp`).
- **Static Analysis**: `clang-tidy` checks include `bugprone-*`, `modernize-*`, `readability-*`, and `performance-*`.

## Current Status & Known Issues

- **Odometry**: STM32 hardware timer initialization for encoders is currently a TODO in `rover-firmware/src/Odometry.cpp`.
- **Telemetry**: Battery voltage in `rover-firmware/src/main.cpp` is currently a placeholder constant.
