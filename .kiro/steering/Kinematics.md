---
inclusion: fileMatch
fileMatchPattern: ['**/Kinematics.*']
---

# Kinematics / IKSolver — Deep Reference

**Files:** `src/Kinematics.cpp`, `include/Kinematics.h`
**Role:** Stateless geometric inverse kinematics for one 3-DOF leg. Given a desired foot
position in 3D space, it computes the coxa/femur/tibia joint angles that place the foot there.
**Consumers:** `GaitController::update` (dynamic, per tick) and
`RobotController::updateHardware` (static posing at boot).

This is a pure math module: a single `static` method, no instance, no member state, no
hardware access. That makes it independently testable and safe to call from anywhere.

---

## 1. Data type

```cpp
struct LegAngles {
    float coxa;   // Shoulder yaw   (deg, 0–180)
    float femur;  // Shoulder pitch (deg, 0–180)
    float tibia;  // Knee pitch     (deg, 0–180)
};
```

## 2. Coordinate frame & conventions

The solver works in a leg-local frame (millimetres):
- **x** — forward/backward. Negative x is *forward* (matches GaitController's `dx = -throttle`).
- **y** — vertical. Negative y is *toward the ground* (the resting pose uses `y ≈ -100`).
- **z** — lateral spread. Negative z is *left*.

Link lengths are pulled from `Config`, never hard-coded here:
`L_COXA = 28`, `L_FEMUR = 50`, `L_TIBIA = 72` (mm).

---

## 3. `IKSolver::calculate(x, y, z, offC, offF, offT)` — step by step

The problem is split into two planes: the coronal/roll plane (Y-Z) to solve the coxa, then
the sagittal/pitch plane to solve femur and tibia via the Law of Cosines.

### Step 1 — Roll plane (Y-Z), solve the coxa
```cpp
float L_yz = sqrt(y*y + z*z);
if (L_yz < Config::L_COXA) L_yz = Config::L_COXA;      // physical clamp
float L_drop = sqrt(L_yz*L_yz - L_COXA*L_COXA);        // vertical reach past the coxa link
float alpha  = atan2(z, abs(y));
float beta   = asin(Config::L_COXA / L_yz);
float theta_c = alpha - beta;                          // coxa angle (rad)
```
- `L_yz` is the straight-line distance from the coxa pivot to the foot in the Y-Z plane.
- Clamping `L_yz ≥ L_COXA` guarantees the `sqrt` and the `asin` below stay real — you can't
  ask for a foot position closer than the coxa link length allows.
- `L_drop` is the *effective* vertical drop available to the femur/tibia after the coxa link
  is accounted for. This value feeds the pitch-plane solve.
- `theta_c` combines the geometric angle to the target (`alpha`) minus the offset introduced
  by the coxa link (`beta`).

### Step 2 — Pitch plane, set up the triangle
```cpp
float D = sqrt(x*x + L_drop*L_drop);
if (D > (L_FEMUR + L_TIBIA)) D = L_FEMUR + L_TIBIA;    // can't exceed full leg reach
if (D < 0.1f) D = 0.1f;                                // avoid divide-by-zero
float angle_to_target = atan2(x, L_drop);
```
`D` is the distance from the femur pivot to the foot. Clamping it to the summed link length
prevents the classic "target unreachable → NaN" failure when the gait asks for an
over-extended stride. The 0.1 floor avoids division by zero when the foot is essentially at
the pivot.

### Step 3 — Law of Cosines for femur & tibia
```cpp
float cos_femur = (L_FEMUR² + D² - L_TIBIA²) / (2·L_FEMUR·D);
float cos_tibia = (L_FEMUR² + L_TIBIA² - D²) / (2·L_FEMUR·L_TIBIA);
cos_femur = clamp(cos_femur, -1, 1);   // singularity guard before acos
cos_tibia = clamp(cos_tibia, -1, 1);
float inner_femur = acos(cos_femur);
float inner_tibia = acos(cos_tibia);
```
The clamps are essential: floating-point rounding can push a cosine a hair beyond ±1, and
`acos` of that is NaN — which would propagate a NaN angle straight to a servo. Always keep
these clamps if you refactor.

### Step 4 — Convert to degrees, bias, offset, clamp
```cpp
float coxa_deg  = theta_c * 180/π;
float femur_deg = (angle_to_target + inner_femur) * 180/π;
float tibia_inner_deg = inner_tibia * 180/π;

angles.coxa  = clamp(90 + coxa_deg  + offC, 0, 180);
angles.femur = clamp(90 + femur_deg + offF, 0, 180);
angles.tibia = clamp(tibia_inner_deg + offT, 0, 180);
```
- The `+90` on coxa and femur re-centers the math (which is symmetric about 0) onto the
  servo's 0–180 range where 90 is mechanical center.
- `offC/offF/offT` are *per-call* geometric offsets. **Note:** current callers pass 0 here;
  the real per-servo calibration offsets live in `ServoController`. If you ever want IK-level
  offsets, this is the hook — but don't duplicate what ServoController already applies.
- Final clamps to [0, 180] are the last safety net before the angle leaves this module.

---

## 4. Why the clamps matter (summary of failure modes prevented)

| Guard | Prevents |
|-------|----------|
| `L_yz ≥ L_COXA` | `sqrt` of negative / `asin` domain error in the roll plane |
| `D ≤ L_FEMUR + L_TIBIA` | Unreachable target → invalid triangle |
| `D ≥ 0.1` | Divide-by-zero in the Law of Cosines |
| `cos_* ∈ [-1, 1]` | `acos` returning NaN from FP rounding |
| final `clamp(0,180)` | Commanding a servo past its travel |

If a leg ever behaves oddly at the edge of its workspace, it's usually one of these clamps
saturating — the solver is returning the closest reachable pose rather than the exact target.

## 5. Extending / modifying

- **Different leg geometry:** change link lengths in `Config`, not here.
- **Adding a 4th DOF or different linkage:** this is where it goes, but keep the method pure
  and stateless — no `Serial`, no hardware, no globals — so it stays unit-testable.
- **Testing:** because it's a free function of numbers, you can exercise it in
  `test/` without any hardware. Feed known targets and assert the returned angles.
