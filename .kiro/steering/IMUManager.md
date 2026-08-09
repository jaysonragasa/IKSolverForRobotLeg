---
inclusion: fileMatch
fileMatchPattern: ['**/IMUManager.*']
---

# IMUManager — Deep Reference

**Files:** `src/IMUManager.cpp`, `include/IMUManager.h`
**Role:** Owns the MPU6050 6-axis IMU. Produces drift-free absolute pitch/roll plus
instantaneous angular rates, which drive the GaitController's auto-balance/PID.
**Consumers:** `RobotController::update` polls it every tick and forwards its outputs to
`GaitController::setIMU` and `setIMUGyro`.

---

## 1. State (members)

| Field | Meaning |
|-------|---------|
| `mpu` | Adafruit MPU6050 driver instance |
| `preferences` | NVS handle (namespace `"robot"`) |
| `pitch, roll` | Raw filtered orientation (deg), before offset subtraction |
| `pitchOffset, rollOffset` | Persistent zero-point calibration (deg) |
| `gyroPitchRate, gyroRollRate` | Instantaneous angular velocity (deg/s) |
| `connected` | True once the chip is detected and configured |
| `lastUpdateTime` | `millis()` timestamp for dt |
| `alpha` (const 0.96) | Complementary-filter blend coefficient |

---

## 2. `init()` — hardware bring-up

```cpp
if (!mpu.begin()) { Serial.println("Failed to find MPU6050 chip"); return false; }
mpu.setAccelerometerRange(MPU6050_RANGE_2_G);   // ±2g: max sensitivity, robot is low-accel
mpu.setGyroRange(MPU6050_RANGE_250_DEG);        // ±250°/s: plenty for balance
mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);     // 21Hz DLPF: kills servo-vibration noise
preferences.begin("robot", false);
pitchOffset = preferences.getFloat("imu_p_off", 0.0f);
rollOffset  = preferences.getFloat("imu_r_off", 0.0f);
connected = true;
```

- **±2 g / ±250°/s** are chosen for sensitivity, not range — a walking robot never sees high
  g or fast spins, so the tightest ranges give the finest resolution.
- **21 Hz bandwidth** is the on-chip digital low-pass filter; it removes the high-frequency
  buzz that 12 servos inject into the chassis, which would otherwise corrupt the accel angle.
- Returns `false` if the chip isn't found; callers should check this. Note `RobotController`
  currently doesn't call `init()` explicitly in the shown boot path — verify the IMU is
  initialized before relying on its output (see "Gotchas").

---

## 3. `update()` — the complementary filter

Runs every main loop. Skips entirely if `!connected`.

### Step 1 — Read & dt
```cpp
sensors_event_t a, g, temp;
mpu.getEvent(&a, &g, &temp);
float dt = (now - lastUpdateTime)/1000.0f;
if (dt > 0.1f) dt = 0.1f;    // cap on long stalls
```

### Step 2 — Axis mapping (mount-orientation dependent!)
The code assumes the MPU6050 is mounted **with its pins facing left**, giving:
- MPU **X → right**, **Y → forward**, **Z → up**.

```cpp
// PITCH = rotation about the X (left-right) axis
float accelPitch = atan2(a.acceleration.y, a.acceleration.z) * 180/π;
gyroPitchRate    = -g.gyro.x * 180/π;

// ROLL = rotation about the Y (fore-aft) axis
float accelRoll  = -atan2(a.acceleration.x, a.acceleration.z) * 180/π;
gyroRollRate     = -g.gyro.y * 180/π;
```
Sign conventions are chosen so that: positive pitch = front dropped (front legs should
extend), positive roll = left dropped (left legs should extend). **If you physically remount
the IMU, this block is the single place to fix the axes/signs.**

### Step 3 — Complementary blend
```cpp
pitch = alpha*(pitch + gyroPitchRate*dt) + (1-alpha)*accelPitch;
roll  = alpha*(roll  + gyroRollRate *dt) + (1-alpha)*accelRoll;
```
- The gyro term (`angle + rate·dt`) is smooth and responsive but drifts over time.
- The accel term is absolute (gravity reference) but noisy under vibration.
- `alpha = 0.96` trusts the gyro 96% short-term and lets the accelerometer slowly (4%) pull
  it back to truth — eliminating long-term drift without the accel noise. Raising alpha =
  smoother but slower to correct; lowering = twitchier but faster.

---

## 4. Accessors

- `getPitch()` / `getRoll()` return `pitch - pitchOffset` / `roll - rollOffset` — i.e. the
  *logical* orientation relative to the calibrated level, which is what balance logic wants.
- `getGyroPitchRate()` / `getGyroRollRate()` return raw rates (no offset) — used directly as
  the PID **derivative** term in GaitController.
- `isConnected()` exposes the hardware flag.

## 5. `calibrate()` — leveling

Snapshots the current filtered `pitch`/`roll` as the new zero offsets and writes them to NVS
(`imu_p_off`, `imu_r_off`). Triggered by the web `/calibrate` endpoint. Procedure: sit the
robot on a level surface, hit calibrate, and "flat" is redefined to the current reading.

## 6. Gotchas

- **`init()` must be called** before `update()` produces meaningful data; otherwise
  `connected` stays false and `update()` early-returns (safe, but no balance). Confirm the
  boot sequence calls it.
- **Mount orientation is baked into Step 2.** Any remount requires editing the axis/sign
  mapping, not just recalibrating.
- **Offsets correct only level bias, not axis errors** — a mis-mounted sensor can't be fixed
  by `calibrate()` alone.
- Filtered angle and the raw gyro rate serve different roles downstream; don't swap them.
