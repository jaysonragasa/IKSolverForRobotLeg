---
inclusion: always
---

# Project Structure

## Layout

```
IKTest/
├── platformio.ini        # Build/upload config, board target, lib_deps
├── include/              # Public headers (.h), one per module + Config.h
├── src/                  # Implementations (.cpp), one per module
├── lib/                  # Local/private libraries (PlatformIO)
├── test/                 # Unit tests (PlatformIO test runner)
├── chasy/                # 3D-printable chassis models (.3mf)
├── steerings/            # Per-module deep-dive documentation (see below)
└── .kiro/steering/       # Kiro steering files (this folder)
```

## Architecture

The firmware is layered. `main.cpp` instantiates two globals — `RobotController` and
`WebManager` — and its `loop()` just pumps `webManager.update()` and `robot.update()`.

- **RobotController** — central state machine and hardware orchestrator. Owns the
  subsystems, runs the deterministic update order (read sensors → physics → drive
  hardware → telemetry), and handles NVS persistence.
- **GaitController** — physics engine: IK target mixing, gait patterns (WALK/TROT/
  PACE/BOUND), and the PID auto-balance loop.
- **Kinematics (`IKSolver`)** — stateless geometric IK; converts a foot (x, y, z)
  target plus calibration offsets into `LegAngles` (coxa/femur/tibia).
- **ServoController** — drives the PCA9685; applies calibration, inversion, and pulse
  mapping to command physical servos.
- **IMUManager** — reads the MPU6050 (pitch/roll and gyro rates), handles leveling.
- **DisplayManager** — renders status/telemetry to the SSD1306 OLED.
- **WebManager** — Wi-Fi, HTTP routing, the Web UI, JSON telemetry, and OTA setup.

Dependency direction: `WebManager` → `RobotController` → subsystems. Subsystems do not
call back up; `RobotController` bridges them.

## Conventions

- One class per module, header in `include/`, implementation in `src/`, same name.
- All hardware constants and calibration live in `include/Config.h`.
- Leg indices: 0=FL, 1=FR, 2=HL, 3=HR. Joint indices: 0=Coxa, 1=Femur, 2=Tibia.

## Module documentation

Detailed, senior-level breakdowns of each module live in `steerings/`. Consult the
relevant doc before making non-trivial changes to a module:

- Config: #[[file:steerings/Config_Documentation.md]]
- RobotController: #[[file:steerings/RobotController_Documentation.md]]
- GaitController: #[[file:steerings/GaitController_Documentation.md]]
- Kinematics: #[[file:steerings/Kinematics_Documentation.md]]
- ServoController: #[[file:steerings/ServoController_Documentation.md]]
- IMUManager: #[[file:steerings/IMUManager_Documentation.md]]
- DisplayManager: #[[file:steerings/DisplayManager_Documentation.md]]
- WebManager: #[[file:steerings/WebManager_Documentation.md]]
