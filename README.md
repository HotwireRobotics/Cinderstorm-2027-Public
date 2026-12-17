# 2026 Hotwire

This repository is **Hotwire Robotics (2990)**'s robot code for the 2026 game, **Rebuilt!** 🟡

[![Hotwire Robotics Logo](assets/hotwire.svg)](https://hotwirerobotics.com)

---

## Overview

**Cinderstorm** is Hotwire’s 2026 competition bot.

---

## Tech Stack

- **WPILib 2026** · **Java 17**
- **CTRE Phoenix 6** — drive and mechanism motors
- **PathPlanner** — autonomous paths and AutoBuilder
- **AdvantageKit** — logging, replay, NT4
- **Limelights** — vision (PoseEstimate, etc.)
- **SysId** — characterization support
- **Networktables** — advantage kit, easier logging (autolog, shorter syntax)

---

## Getting Started

### Prerequisites

- [WPILib VS Code](https://docs.wpilib.org/en/stable/docs/zero-to-robot/step-2/wpilib-setup.html) (or compatible IDE) for 2026
- Java 17
- Team number **2990** set in `.wpilib/wpilib_preferences.json` (already configured)

### Build & Deploy

```bash
# Build
./gradlew build

# Deploy to robot (when connected)
./gradlew deploy

# Run tests
./gradlew test
```

- **Simulation:** Not implemented.
- **PathPlanner paths** live in `src/main/deploy/pathplanner/paths/` and are deployed with the project.

---