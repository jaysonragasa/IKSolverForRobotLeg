---
inclusion: always
---

# Product: ASKALBOT RC

ASKALBOT RC is the firmware for a four-legged (quadruped) walking robot built on an
ESP32-S3. It drives 12 hobby servos (3 per leg) through a PCA9685 PWM driver, using
a geometric inverse kinematics (IK) solver to position each foot in 3D space.

## What it does

- **Inverse kinematics posing** — place each foot at an (x, y, z) target and the
  solver computes the coxa/femur/tibia servo angles.
- **Gait generation** — autonomous walking patterns: WALK (creep), TROT, PACE, BOUND.
- **Auto-balance** — a PID loop reads the MPU6050 IMU and adjusts leg targets to keep
  the body level on uneven ground.
- **Web control** — an onboard HTTP server serves a joystick/telemetry UI and a JSON
  API for live control, PID tuning, and calibration.
- **Persistent calibration** — pose, PID gains, toggles, and per-joint zero offsets
  are saved to ESP32 NVS flash so the robot restarts in its last known state.
- **OTA updates** — firmware is flashed wirelessly over Wi-Fi (ArduinoOTA / espota).

## Legs and joints

Legs are indexed 0–3 in this order: **FL (Front-Left), FR (Front-Right),
HL (Hind-Left), HR (Hind-Right)**. Each leg has three joints: **coxa** (shoulder yaw),
**femur** (shoulder pitch), and **tibia** (knee pitch).

## Design priorities

- **Safe start** — on boot the robot restores its last pose from NVS rather than
  snapping to a default, to avoid damaging the chassis or servos.
- **Non-blocking loop** — the main loop polls sensors, runs physics, drives hardware,
  and reports telemetry every cycle without blocking calls.
- **Hardware abstraction** — logical leg/joint indices are decoupled from physical
  PCA9685 wiring so the builder can wire legs to whichever pins are convenient.
