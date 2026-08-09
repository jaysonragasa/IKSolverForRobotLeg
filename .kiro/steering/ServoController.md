---
inclusion: fileMatch
fileMatchPattern: ['**/ServoController.*']
---

# ServoController — Deep Reference

**Files:** `src/ServoController.cpp`, `include/ServoController.h`
**Role:** The lowest hardware layer. Wraps the Adafruit PCA9685 16-channel PWM driver and
translates a logical joint angle (0–180°) into a calibrated I2C PWM pulse. Every servo
command in the firmware ends here.
**Consumers:** `GaitController::update` and `RobotController::updateHardware`, both via
`setAngle(pin, angle)`.

---

## 1. Per-channel state (16-element arrays, indexed by physical PCA9685 pin)

| Array | Type | Meaning | Default |
|-------|------|---------|---------|
| `_maxAngles[16]` | float | Physical geometric travel limit of that servo | 180.0 |
| `_inverts[16]` | int8_t | 1 = normal rotation, −1 = mirrored | 1 |
| `_enabled[16]` | int8_t | 1 = actively driven, 0 = limp (0 PWM) | 1 |
| `_servoOffsets[16]` | float | Zero-point spline calibration (deg) | 0.0 |

Indexing by physical pin (not by leg) is deliberate: `setAngle` receives a raw PCA9685
channel, so the driver stays agnostic about robot geometry.

---

## 2. Constructor — calibration bootstrap

Two phases:
1. **Defaults:** every one of the 16 channels is set to the safe defaults above. This means
   an unmapped/unused channel behaves sanely (full range, enabled, no offset, upright).
2. **Apply Config calibration by leg:** iterates legs 0–3, reads each joint's physical pin
   from `Config::LEGS[i]`, and copies that joint's calibration from
   `Config::LEG_CALIBRATIONS[i]` into the array slot for that pin.

Because calibration is stored *per leg* in Config but applied *per pin* here, the
logical↔physical mapping is honored automatically: re-wire a leg to different pins in
`Config::LEGS`, and its calibration follows it with no code change. Each pin write is guarded
by `pin < 16`.

---

## 3. `begin()` — PCA9685 init

```cpp
_pwm.begin();
_pwm.setOscillatorFrequency(27000000);   // 27 MHz
_pwm.setPWMFreq(Config::SERVO_FREQ);      // 50 Hz
```
- **27 MHz oscillator:** the PCA9685's nominal internal clock is ~25 MHz but varies per chip;
  27 MHz is the empirically-tuned value that makes the requested pulse widths land accurately
  for these servos. If pulses seem systematically off, this is the knob.
- **50 Hz** is standard for analog hobby RC servos (20 ms frame).

> This must run *after* I2C is up. `RobotController::begin()` orders `servoController.begin()`
> and then re-asserts `Wire.begin(6,7)` because Adafruit's `begin()` resets the I2C pins.

---

## 4. Simple setters/getters

`setMaxAngle/getMaxAngle`, `setInvert`, `setEnabled`, `setOffset/getOffset` — all guarded by
`pin < 16`, all mutate the corresponding array. `setOffset` is the one called at runtime:
`RobotController::setLogicalOffset` routes web calibration adjustments here (and persists them
to NVS separately).

---

## 5. `setAngle(pin, angle)` — the command pipeline

The single most important method. Order of operations matters:

```cpp
if (pin >= 16) return;                         // 1. bounds guard
angle += _servoOffsets[pin];                   // 2. apply zero-point calibration
if (_enabled[pin] == 0) {                       // 3. disabled → go limp
    _pwm.setPWM(pin, 0, 0);                      //    (zero pulse cuts drive)
    return;
}
if (_inverts[pin] == -1)                        // 4. mirror if needed
    angle = _maxAngles[pin] - angle;
angle = angle * (_maxAngles[pin] / 180.0);      // 5. scale into physical range
if (angle < 0) angle = 0;                        // 6. clamp
if (angle > _maxAngles[pin]) angle = _maxAngles[pin];
float pulseF = SERVO_MIN                          // 7. map angle → pulse ticks
    + (angle / _maxAngles[pin]) * (SERVO_MAX - SERVO_MIN);
_pwm.setPWM(pin, 0, (uint16_t)pulseF);           // 8. transmit over I2C
```

Notes on each stage:
- **Step 2 (offset first):** the calibration offset is added *before* inversion and scaling,
  so it's expressed in intuitive "degrees at the joint."
- **Step 3 (limp):** a `setPWM(pin,0,0)` writes a full-off signal so the servo stops holding
  torque. Used to disable a joint (e.g. a dead/removed servo) without code changes — set
  `enabled = 0` in Config.
- **Step 4 (invert):** mirroring is done relative to `_maxAngles[pin]`, so an inverted servo's
  travel stays within its own physical limit.
- **Steps 5–6 (scale + clamp):** maps the logical 0–180 request into the servo's real travel
  and hard-clamps, so a servo with `maxAngle = 148` never gets pushed past 148°.
- **Step 7 (pulse map):** linear map to `[SERVO_MIN, SERVO_MAX]` = `[150, 600]` ticks (the
  12-bit PCA9685 count corresponding to ~1–2 ms pulses at 50 Hz).

---

## 6. Pulse/tick reference

- PWM resolution: 12-bit (0–4095) per channel.
- `SERVO_MIN = 150`, `SERVO_MAX = 600` (from `Config`). These correspond to the min/max pulse
  widths for these servos; widen them only if a servo can safely travel further.
- `SERVO_FREQ = 50 Hz`.

## 7. Common tasks & pitfalls

- **A joint moves the wrong way:** flip its `invert` in `Config::LEG_CALIBRATIONS`, don't
  negate angles upstream.
- **A joint is mechanically offset / spline misaligned:** adjust its `offset` (via the web
  `/offset` endpoint at runtime, or Config for a permanent default).
- **A servo buzzes/strains at the limit:** lower its `maxAngle` in Config.
- **Disable a joint safely:** set `enabled = 0` — it goes limp instead of fighting.
- **Don't** add geometry or gait logic here. This layer only knows pins, angles, and pulses.
