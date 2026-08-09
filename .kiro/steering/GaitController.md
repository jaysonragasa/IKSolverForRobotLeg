---
inclusion: fileMatch
fileMatchPattern: ['**/GaitController.*']
---

# GaitController — Deep Reference

**Files:** `src/GaitController.cpp`, `include/GaitController.h`
**Role:** The physics/animation engine. Every main-loop tick it turns remote-control
intent plus IMU feedback into four per-leg foot targets, solves inverse kinematics for
each, and commands the servos. This is the most intricate module in the firmware.

**Collaborators:** holds a reference to `ServoController` (constructor-injected); calls
`IKSolver::calculate`; reads leg pin map from `Config::LEGS`. It is driven by
`RobotController`, which feeds it IMU data and calls `update()`.

---

## 1. State (member variables)

| Field | Meaning |
|-------|---------|
| `rcThrottle, rcYaw, rcPitch, rcRoll, rcStrafe` | Raw RC inputs, range roughly −1..1 |
| `imuPitch, imuRoll` | Absolute body orientation from IMU (deg) |
| `gyroPitchRate, gyroRollRate` | Angular velocity from IMU (deg/s), used as PID derivative |
| `imuDeadband` | Noise floor (deg); errors smaller than this are zeroed |
| `kp, ki, kd` | PID gains |
| `integralPitch, integralRoll` | Accumulated PID integral terms |
| `autoBalanceEnabled` | Master switch for balance assistance |
| `pidEnabled` | Selects full PID vs pure proportional balance |
| `gaitPhase` | Global gait cycle position, 0.0–1.0 |
| `lastGaitTime` | `millis()` timestamp for dt calculation |
| `pidMultiplier` | Blend factor: 1.0 = full auto-balance, 0.0 = full manual pose |
| `currentGaitType` | WALK / TROT / PACE / BOUND (defaults to TROT) |

> **Uninitialized-field caution:** the constructor initializer list does **not** set
> `autoBalanceEnabled`, `pidEnabled`, or `currentGaitType` explicitly in the list (though
> `currentGaitType` has an in-class default of `TROT`). In practice `RobotController::begin()`
> calls `setToggles()` and `setPID()` at boot, so these get defined before the first
> `update()`. Keep that ordering — don't call `update()` before the setters run.

---

## 2. Setters (input plumbing)

All trivial assignment methods, called by `RobotController`:

- `setRC(t,y,p,r,s)` — latch joystick vector. (Contains commented-out serial debug.)
- `setIMU(pitch, roll)` — latch absolute orientation.
- `setIMUGyro(pitchRate, rollRate)` — latch angular velocity for the D term.
- `setPID(p,i,d)` — update gains live.
- `setIMUDeadband(db)` — update noise floor.
- `setToggles(autoBal, pid)` — enable/disable balance and PID.
- `setGaitType(type)` — switch gait pattern.

None of these persist to NVS themselves — `RobotController`'s equivalents do the persistence,
then call these to update the live engine.

---

## 3. `update(baseX, baseY, baseZ)` — the tick, stage by stage

`baseX/Y/Z` is the resting foot target for all legs (the stored IK pose, default
`(0, -100, 28)`). Every stage below mutates a per-leg copy of this base.

### Stage 0 — Delta time
```cpp
float dt = (now - lastGaitTime) / 1000.0f;
if (dt > 0.1f) dt = 0.1f;   // cap at 100ms
```
The 100 ms cap is a safety valve: if a Wi-Fi stall freezes the loop, an un-capped dt would
make the integrators and phase jump wildly ("physics explosion"). Capping bounds each step.

### Stage 1 — Input smoothing (low-pass filter)
Two lerp rates derived from dt:
- `moveLerp = 4·dt` — locomotion channels (throttle, yaw, strafe): fast, responsive.
- `poseLerp = 2·dt` — pose channels (pitch, roll): slow, "buttery" chassis motion.

Both clamp to ≤ 1.0. Each smoothed value chases its target: `s += (raw - s) * lerp`. The
`s_*` accumulators are `static` locals, so they persist across calls (effectively singleton
filter state, valid because there's one GaitController).

### Stage 2 — Derived magnitudes
- `moveSpeed = √(throttle² + yaw² + strafe²)`, clamped to 1.0.
- `poseSpeed = √(pitch² + roll²)`.
- `activeInput = max(moveSpeed, poseSpeed)` — "is the operator doing anything?"

### Stage 3 — Gait phase advancement
- **Moving** (`moveSpeed > 0.02`): `gaitPhase += dt · moveSpeed · 2.0`, wrapping at 1.0 —
  so full stick = up to 2 gait cycles per second, and slow stick = slow steps.
- **Stopped:** phase eases toward the nearest *resting* posture (0.0 or 0.5) so whichever
  legs are mid-swing finish their step and plant, instead of freezing in the air. Values
  near a rest point snap to it.

### Stage 4 — PID fade (`pidMultiplier`)
Cross-fades between auto-balance and manual posing so they don't fight:
- Active input (`activeInput > 0.05`): `pidMultiplier -= dt·2.0` (fade balance out fast).
- Idle at a rest phase (0.0 or 0.5): `pidMultiplier += dt·1.0` (fade balance back in slower).
- Clamped to [0, 1].

### Stage 5 — Per-leg loop (`i = 0..3`)
Each leg starts from `(baseX, baseY, baseZ)` and accumulates offsets:

**5a. Pitch/roll offsets.** Manual: `s_pitch·40mm`, `s_roll·40mm`. If `autoBalanceEnabled`:
- Error = current IMU angle − 0 (target is flat). Zeroed if within `imuDeadband`.
- If `pidEnabled`: full PID.
  - Integral accumulates `error·dt`, clamped to ±20 (anti-windup).
  - Derivative is the **gyro rate directly** (not error delta) — cleaner, less noise.
  - `stabOffset = kp·error + ki·integral + kd·gyroRate`.
  - When `pidMultiplier` hits 0, integrators are zeroed to prevent stale windup.
- Else: pure proportional (`error · 1.0`).
- Final blend: `offset = stab·pidMultiplier + manual·(1 − pidMultiplier)`.

**5b. Offset polarity by leg position** (this is the geometry that turns a scalar offset
into a body tilt):
- Pitch: front legs (i<2) get `+pitchOffset`, hind legs get `−pitchOffset`.
- Roll: left legs (even i) get `+rollOffset`, right legs (odd i) get `−rollOffset`.

**5c. Gait phase offset & stride params** per `GaitType`. Stride shaping
(`swingRatio`, `stepHeight`, `stepLength`, `liftShape`) is read from
`Config::GAITS[(int)currentGaitType]` — **not** hard-coded in the switch. The switch only
sets each leg's phase offset. Tune the feel of a gait in `Config.h`, not here.

| Gait | swingRatio | stepHeight | stepLength | liftShape | Phase offsets (leg → +phase) |
|------|-----------|-----------|-----------|-----------|------------------------------|
| WALK | 0.25 (one leg airborne, most stable) | 15 mm | 80 mm | 1.00 | FL 0.00, HR 0.25, FR 0.50, HL 0.75 |
| TROT | 0.50 (diagonal pairs) | **35 mm** | **55 mm** | **0.55** | FR & HL +0.50 |
| PACE | 0.50 (lateral pairs) | 15 mm | 80 mm | 1.00 | FR & HR +0.50 (right side vs left) |
| BOUND | 0.50 (front/back pairs) | 15 mm | 80 mm | 1.00 | HL & HR +0.50 (hind vs front) |

TROT is tuned as a Boston Dynamics "Spot"-style **marching trot**: a tall, crisp foot lift
that holds high through mid-swing, with a shorter, more deliberate stride. The other gaits
keep the original gentle low shuffle (`liftShape = 1.0`). `legPhase` wraps to stay in [0, 1).

**5d. Stride generation** (only when `moveSpeed > 0.05` or mid-cycle):
- If `legPhase < swingRatio` → **swing**: `swingProgress = legPhase/swingRatio` (0→1); foot
  lifts by `pow(sin(swingProgress·π), liftShape)·stepHeight`.
  - `liftShape = 1.0` → plain `sin` arc (smooth shuffle).
  - `liftShape < 1.0` → flat-topped **marching** profile: the foot snaps up, hangs high
    through mid-swing, then snaps back down (the Spot look). TROT uses 0.55.
- Else → **stance**: `stanceProgress = (legPhase − swingRatio)/(1 − swingRatio)`.
- Direction vector: `dx = −s_throttle` (forward is −X physically), `dz = s_strafe`, and yaw
  adds ±`s_yaw` to dx per side (left legs −, right legs +) to rotate in place.
- Foot travel uses cosine easing: swing uses `−cos(swingProgress·π)` (−1→1), stance uses
  `+cos(stanceProgress·π)` (1→−1), scaled by `stepLength/2`.

**5e. Disabled experiments** (present as commented code — read before touching):
- *Cat-walk centerline tracking* (`catWalkZ`): pulled feet toward the body centerline for a
  feline gait. Currently multiplied by 0, so inert.
- *Pogo/spine flexion* (`flexY`): bounced the body vertically per stride. Disabled because
  at speed it drove target Y deeply negative, extending legs into the ground during swing →
  negative clearance → the robot propelled itself *backward*.

**5f. Solve & command.**
```cpp
LegAngles angles = IKSolver::calculate(x, y, z, 0, 0, 0);
servoController.setAngle(Config::LEGS[i].coxa,  angles.coxa);
servoController.setAngle(Config::LEGS[i].femur, angles.femur);
servoController.setAngle(Config::LEGS[i].tibia, angles.tibia);
```
IK is called with **zero** joint offsets here; per-servo calibration offsets are applied
later inside `ServoController::setAngle`. Don't double-apply them here.

---

## 4. Debug logging

Throttled to once per second via a `static lastDebugTime`. Prints dt, raw vs smoothed
throttle, move/gait/leg phase, the leg-0 target `(x,y,z)`, and the resulting `(c,f,t)`
angles. Useful when tuning gaits; it's cheap because it's rate-limited.

---

## 5. Tuning knobs

**Per-gait stride shaping lives in `Config::GAITS[]`** (indexed by `GaitType`):
`swingRatio`, `stepHeight`, `stepLength`, `liftShape`. Change how a gait feels there — the
engine reads it each tick. See the table in §5c for current values.

The following are still local literals inside `update()`:

| Constant | Value | Effect |
|----------|-------|--------|
| dt cap | 0.1 s | Max physics step |
| moveLerp / poseLerp | 4·dt / 2·dt | Input responsiveness |
| gait speed | ·2.0 | Max 2 cycles/sec at full stick |
| manual pitch/roll range | 40 mm | Max chassis lean from stick |
| integral clamp | ±20 | PID anti-windup |

If you find yourself changing these often, consider promoting them into `Config` too.

## 6. Common tasks

- **Add a new gait:** extend the `GaitType` enum (header), add a matching `GaitParams` entry
  to `Config::GAITS[]`, add a `case` in the 5c switch with its phase offsets, and update the
  `handleGaitType` bounds check in WebManager.
- **Change a gait's feel (height/stride/marchiness):** edit `Config::GAITS[]`. `liftShape`
  below 1.0 gives a flatter, snappier "marching" step; 1.0 is a smooth arc.
- **Change balance feel:** tune via the web `/pid` and `/deadband` endpoints (persisted);
  don't hard-code gains.
- **Debug a limp/twitchy leg:** first suspect `Config` calibration (invert/offset/enabled),
  not this file — GaitController passes clean angles; ServoController applies calibration.
