# GridRunner: Semi-Autonomous Rover System

*(Formerly `ggGridRunner` / `ggRover`.)*

A modular, object-oriented C++ monorepo for a dual-hardware rover system using PlatformIO.

## Project Goals
- Modular control: separate the Rover's low-level hardware control from the Controller's user interface.
- Semi-autonomous operation: support manual control via PS4 Bluetooth gamepad with real-time telemetry feedback (IMU, ToF, Environment).
- Extensible architecture: provide a C++ foundation for adding autonomous navigation and advanced sensor fusion.

## Documentation

- [docs/hardware.md](docs/hardware.md): hardware spec sheet with BOM, ratings, I2C address map and open decisions (ESC, servo model). Authoritative source for what the hardware is.
- [docs/pinouts.md](docs/pinouts.md): pin map for both MCUs. Authoritative source for where each pin is wired.
- [docs/roadmap.md](docs/roadmap.md): milestones (Motors spin to Heading hold), then the phased task list behind them.
- [CLAUDE.md](CLAUDE.md): build commands and code-style rules for AI tooling and contributors.
- [SkyGrid plan](https://github.com/garykuepper/ggSkyGrid/blob/main/PLAN.md) (private): status, priorities and gates.

## System Architecture

### 1. Rover (STM32 Blue Pill)
The vehicle controller. It drives the motors and collects sensor data.
- Hardware: STM32F103C8, 4WD DC Motors with Encoders.
- Sensors: MPU-9250 (IMU), VL53L0X (ToF), BME280 (Environmental).
- Communication: XBee (Serial) for remote link.

### 2. Remote Controller (Arduino Pro Micro)
The handheld unit for pilot control and telemetry display.
- Hardware: SparkFun Pro Micro (ATmega32U4, 16 MHz, 5 V).
- Interface: Hobbytronics USB Host (I2C) for PS4 DualShock 4 support, SSD1306 OLED for feedback.
- Communication: XBee (Serial) for rover link.

## Project Structure
```text
/GridRunner
├── shared/                  # Binary-safe communication protocols
│   └── Protocol.h           # Shared Control/Telemetry packets
├── rover-firmware/          # STM32 low-level firmware
│   ├── include/             # Class headers (Drivetrain, Odometry, etc.)
│   └── src/                 # Implementation and main loop
└── controller-firmware/     # Pro Micro remote firmware
    ├── include/             # Dashboard and Gamepad interfaces
    └── src/                 # Implementation and main loop
```

## Engineering Standards
- Formatting: Google C++ Style (2-space indent) enforced via `.clang-format`.
- Naming: `PascalCase` for Classes, `camelCase` for methods/variables.
- Build system: PlatformIO with strictly defined `platformio.ini` environments.
