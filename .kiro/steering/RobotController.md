---
inclusion: fileMatch
fileMatchPattern: ['**/RobotController.*']
---

# RobotController — Deep Reference

**Files:** `src/RobotController.cpp`, `include/RobotController.h`
**Role:** The central state machine and hardware orchestrator — the "main thread" of the
robot logic. It owns every subsystem, enforces a deterministic per-loop execution order, and
is the *only* module that persists state to NVS.
**Owns:** `ServoController`, `DisplayManager`, `GaitController`, `IMUManager`, and a
`Preferences` (NVS) handle.
**Driven by:** `main.cpp` (`robot.begin()` once, `robot.update()` every loop) and
`WebManager` (which forwards all HTTP commands to its setters).

Bridges three domains: **hardware** (I2C, OLED, servos, IMU), **physics**
(GaitController, IKSolver), and **persistence** (NVS).

---

## 1. Construction

```cpp
RobotController() : gaitController(servoController), tX(0), tY(-100), tZ(28) {}
```
- `gaitController(servoController)` wires the dependency: the gait engine gets a reference to
  the servo driver. Declaration order in the header matters — `servoController` must be
  declared before `gaitController` so it's constructed first.
- Initial IK pose `(0, -100, 28)` is a safe default standing pose, later overwritten from NVS.

---

## 2. `begin()` — boot sequence (order is load-bearing)

1. **I2C:** `Wire.begin(6, 7)` — SDA=6, SCL=7 on this ESP32-S3.
2. `displayManager.begin()` then `servoController.begin()`.
3. **Critical I2C re-assertion:** Adafruit's OLED and PWM libraries internally call
   `Wire.begin()` *with no arguments*, which on the ESP32-S3 resets the I2C pins to defaults.
   So `begin()` calls `Wire.begin(6, 7)` **again** after those libraries init. Removing or
   reordering this silently breaks the bus. ⚠️ Keep it.
4. `Wire.setClock(400000)` — 400 kHz fast-mode I2C for snappy OLED refresh.
5. **Restore from NVS** (namespace `"robot"`, opened with `preferences.begin("robot", false)`):
   - IK pose: `ik_tx`, `ik_ty` (default −100), `ik_tz` (default 28).
   - PID gains `pid_p/i/d` → `gaitController.setPID`.
   - IMU deadband `imu_db` → `gaitController.setIMUDeadband`.
   - Toggles `ab_en`, `pid_en` → `gaitController.setToggles`.
   - Per-joint logical offsets `off_l{leg}_{c|f|t}` → `servoController.setOffset` for each
     joint's physical pin (via `Config::LEGS`).
6. `updateHardware()` — command the restored pose immediately (safe-start).

> **⚠️ Known gap:** `begin()` as written does **not** call `imuManager.init()` (the call is
> commented out). Without it, `IMUManager::connected` stays false and auto-balance silently
> does nothing. If balance isn't working, this is the first thing to check/restore.

---

## 3. `update()` — the heartbeat (called every main loop)

Deterministic order: **read sensors → feed physics → drive hardware → report telemetry.**
1. `imuManager.update()` — refresh orientation via the complementary filter.
2. Push IMU data down: `gaitController.setIMU(pitch, roll)` and
   `setIMUGyro(pitchRate, rollRate)`.
3. `gaitController.update(tX, tY, tZ)` — run the physics tick, which solves IK and commands
   all servos.
4. **Telemetry throttle (once per 1000 ms):** compute `loopHz` from `frameCount`, read
   `ESP.getFreeHeap()`, check `WiFi.status()`, and refresh the OLED with rate/RAM/IP. Reset
   the frame counter.

Loop-Hz tracking is a lightweight health metric; a sudden drop signals the loop is being
blocked somewhere (often Wi-Fi or a bad delay).

---

## 4. Setters — the command + persistence pattern

Every public setter follows the same rule: **write to NVS *and* update the live subsystem**,
so a reboot restores the exact prior state.

| Method | Persists (NVS key) | Live effect |
|--------|--------------------|-------------|
| `setIK(tx,ty,tz)` | `ik_tx/ty/tz` | Updates the resting pose used by the gait tick |
| `setRC(t,y,p,r,s)` | — (transient) | Forwards joystick to `gaitController.setRC` |
| `setPID(p,i,d)` | `pid_p/i/d` | `gaitController.setPID` |
| `setIMUDeadband(db)` | `imu_db` | `gaitController.setIMUDeadband` |
| `setToggles(ab,pid)` | `ab_en`, `pid_en` | `gaitController.setToggles` |
| `setGaitType(type)` | — (transient) | `gaitController.setGaitType` |
| `setLogicalOffset(leg,joint,off)` | `off_l{leg}_{c/f/t}` | `servoController.setOffset(pin,off)` |
| `calibrateIMU()` | (IMU writes its own) | `imuManager.calibrate()` |

Note `setRC` and `setGaitType` are intentionally *not* persisted — live control state, not
configuration.

### Offset key mapping
`setLogicalOffset` / `getLogicalOffset` translate a (leg, joint) pair into both a physical
pin (via `Config::LEGS`) and an NVS key suffix (`_c`/`_f`/`_t`). Joint index: 0=coxa, 1=femur,
2=tibia.

---

## 4b. Static poses (`setPose` / pose-hold)

Separate from the single-target IK pose, `RobotController` supports **named per-leg static
poses** (`PoseId::IDLE`, `SIT`, `POWER_DOWN`, `POWER_UP`) defined in `Config` as `BodyPose`
(one `FootTarget` per leg). This is what expresses stances the uniform IK pose can't, e.g.
SIT (hind legs folded, front standing) or POWER_DOWN (all legs folded/crouched).

- `setPose(id)` selects the target `BodyPose`, seeds `poseCurrent[]` from the current pose on
  first entry (so the move starts smoothly), zeroes the RC vector, and sets `poseActive`.
- While `poseActive`, `update()` **bypasses the gait engine**: it lerps `poseCurrent[]` toward
  `poseTarget[]` by `Config::POSE_LERP` each tick, solves IK per leg, and commands the servos.
- `setRC(...)` with any non-zero input clears `poseActive`, handing control back to the gait
  engine — so driving the joystick or a movement button automatically exits the pose.
- POWER_UP and IDLE both map to `POSE_IDLE`. POWER_DOWN holds a folded pose with **torque on**
  (it does not go limp). All pose targets are tunable in `Config`.

## 5. `updateHardware()` — static posing bypass

Solves IK once for `(tX, tY, tZ)` and commands all four legs directly, bypassing the gait
engine. Also caches the result in `currentAngles[]` for the display getters
(`getCoxaAngle/getFemurAngle/getTibiaAngle`). Used at boot and whenever a static pose should
snap into place without gait animation.

---

## 6. Getters for the Web UI

`getTX/TY/TZ` return cached pose fields. The remaining getters
(`getAutoBalance`, `getPIDEnabled`, `getKp/Ki/Kd`, `getDeadband`) read **straight from NVS on
every call** rather than a cached member.

> **Performance note:** NVS reads are cheap enough for the ~1 Hz web `/state` poll, but don't
> call these getters inside a hot loop — cache the value if you need it per tick.

## 7. Common tasks & pitfalls

- **Adding a new persisted setting:** follow the pattern — add an NVS key, write it in the
  setter, load it in `begin()`, and expose a getter if the UI needs it.
- **Balance not working:** check that `imuManager.init()` actually runs (see §2 warning) and
  that `ab_en` is set.
- **I2C devices flaky after boot:** verify the `Wire.begin(6,7)` re-assertion still follows
  the Adafruit `begin()` calls.
- **Keep this module as an orchestrator** — geometry belongs in Kinematics, motion in
  GaitController, pulses in ServoController. RobotController just sequences and persists.
