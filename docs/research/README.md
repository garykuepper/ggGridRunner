# GridRunner Research Documentation Index

This directory contains research specifications, architecture blueprints, and workflow automation guides for the **GridRunner** semi-autonomous hardware and simulation ecosystem.

## Master Guides

- **[Master Workflow & Architecture Guide](ggrover-automated-workflow-master.md)**  
  The single source of truth for the end-to-end automated engineering workflow: from Onshape Cloud CAD and FreeCAD MCP, through Rumoca & CasADi symbolic kinematics, Webots 3D simulation, to headless PrusaSlicer CLI slicing and OctoPi wireless 3D print deployment.
- **[Embedded Rust STM32 Rover Research Synthesis](2026-12-23-embedded-rust-stm32-synthesis.md)**  
  Verified feasibility, STM32F103C8 timer/pin reality check, AI-agent verification ladder, MPU-9250 raw-I2C / ROS 2 EKF path, and `gg-library` reference index (13 datasheets & Rust books) for transitioning the rover firmware to `no_std` Rust.

## Key Hardware & Technical Specs

- **[Hardware Specification Sheet](../hardware.md):** BOM, motor ratings, battery configuration, and sensors.
- **[Pinouts Specification](../pinouts.md):** Detailed electrical connection mappings for STM32 Blue Pill & SparkFun Pro Micro.
- **[Development Roadmap](../roadmap.md):** Phased software and hardware development milestones.
