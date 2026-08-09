---
inclusion: always
---

# Tech Stack & Build Commands

## Platform

- **Build system:** PlatformIO (project config in `platformio.ini`)
- **Framework:** Arduino
- **Target board:** `dfrobot_firebeetle2_esp32s3` (ESP32-S3, 4MB flash QIO / 2MB PSRAM QSPI)
- **Active environment:** `esp32-s3-fh4r2`
- **Monitor baud:** 115200
- **Serial over native USB:** enabled via `-DARDUINO_USB_CDC_ON_BOOT=1`
- **PSRAM:** enabled via `-DBOARD_HAS_PSRAM`; memory type `qio_qspi`
- **Partitions:** `min_spiffs.csv`

## Libraries (managed via `lib_deps`)

- `adafruit/Adafruit MPU6050` — IMU (accel/gyro) for auto-balance
- `adafruit/Adafruit PWM Servo Driver Library` — PCA9685 servo control
- `khoih-prog/ESP32_ISR_Servo` — ISR-based servo timing
- `wollewald/INA219_WE` — current/voltage sensing
- `adafruit/Adafruit SSD1306` + `Adafruit GFX Library` — OLED status display

Pin versions when adding/upgrading dependencies; match the exact versions already in
`platformio.ini`.

## Common commands

Run these from the project root. On Windows use `;` as the command separator, not `&&`.

```
pio run                          # Build the active environment
pio run --target upload          # Build and upload (OTA by default, see below)
pio device monitor               # Open serial monitor at 115200
pio run --target clean           # Clean build artifacts
```

## Upload / flashing

- Upload is configured for **OTA** (`upload_protocol = espota`) to `upload_port`
  (currently an IP address in `platformio.ini`).
- The robot must be powered and on Wi-Fi to receive an OTA update.
- For first-time flashing or recovery, switch to a USB serial upload by commenting out
  the `upload_protocol` / `upload_port` lines.

## Conventions

- **Config lives in `include/Config.h`** — Wi-Fi credentials, servo pulse bounds,
  logical-to-physical pin mapping, per-leg calibration, and link lengths (mm). Change
  hardware constants here, not scattered through the code.
- **Doxygen-style comments** — headers use `@brief`, `@param`, `@return`. Match this
  style for every new public class and method.
- **`constexpr` / namespaces** for compile-time constants (see `Config`).
- **No blocking calls** in the main loop or `update()` methods; keep the heartbeat free.
- Keep logical leg/joint indices decoupled from physical PCA9685 pins.
