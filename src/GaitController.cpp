#include "GaitController.h"
#include "Kinematics.h"
#include "Config.h"
#include <math.h>

/**
 * @brief Constructs a new GaitController and zeroes out telemetry and state.
 * @param servoController Reference to the driver layer.
 */
GaitController::GaitController(ServoController& servoController)
    : servoController(servoController), rcThrottle(0), rcYaw(0), rcPitch(0), rcRoll(0), rcStrafe(0), 
      imuPitch(0), imuRoll(0), gyroPitchRate(0), gyroRollRate(0), imuDeadband(0.0f),
      kp(1.0f), ki(0.0f), kd(0.0f), integralPitch(0), integralRoll(0),
      gaitPhase(0.0f), lastGaitTime(0), pidMultiplier(1.0f) {}

void GaitController::setRC(float t, float y, float p, float r, float s) {
    rcThrottle = t;
    rcYaw = y;
    rcPitch = p;
    rcRoll = r;
    rcStrafe = s;
    
    // Serial.print("GaitController:setRC()");
    // Serial.print("t: ");
    // Serial.print(t);
    // Serial.print(" y: ");
    // Serial.print(y);
    // Serial.print(" p: ");
    // Serial.print(p);
    // Serial.print(" r: ");
    // Serial.print(r);
    // Serial.print(" s: ");
    // Serial.println(s);
}

void GaitController::setIMU(float pitch, float roll) {
    imuPitch = pitch;
    imuRoll = roll;
}

void GaitController::setIMUGyro(float pitchRate, float rollRate) {
    gyroPitchRate = pitchRate;
    gyroRollRate = rollRate;
}

void GaitController::setPID(float p, float i, float d) {
    kp = p;
    ki = i;
    kd = d;
}

void GaitController::setIMUDeadband(float db) {
    imuDeadband = db;
}

/**
 * @brief Toggles for balancing and PID loop usage.
 * @param autoBal Enable auto-balance.
 * @param pid Enable PID loop instead of raw proportional.
 */
void GaitController::setToggles(bool autoBal, bool pid) {
    autoBalanceEnabled = autoBal;
    pidEnabled = pid;
}

void GaitController::setGaitType(GaitType type) {
    currentGaitType = type;
}

/**
 * @brief Main physics execution loop. Runs every iteration of the main loop.
 * Integrates IMU auto-balancing, translates joystick vectors, calculates
 * walking gaits, handles animation overrides, and sends final targets to IK.
 * 
 * @param baseTx Absolute target X.
 * @param baseTy Absolute target Y.
 * @param baseTz Absolute target Z.
 */
void GaitController::update(float baseX, float baseY, float baseZ) {
    // Serial.print("baseX: ");
    // Serial.print(baseX);
    // Serial.print(" baseY: ");
    // Serial.print(baseY);
    // Serial.print("baseZ: ");
    // Serial.println(baseZ);

    unsigned long now = millis();
    float dt = (now - lastGaitTime) / 1000.0f;
    lastGaitTime = now;
    if (dt > 0.1f) dt = 0.1f; // Cap dt to 100ms to prevent physics explosions on WiFi lag

    // --- SMOOTHING (LOW-PASS FILTER) ---
    static float s_throttle = 0, s_yaw = 0, s_pitch = 0, s_roll = 0, s_strafe = 0;
    
    float moveLerp = 4.0f * dt; // fast enough for walking responsiveness
    float poseLerp = 2.0f * dt; // buttery smooth for chassis posing
    if (moveLerp > 1.0f) moveLerp = 1.0f;
    if (poseLerp > 1.0f) poseLerp = 1.0f;

    s_throttle += (rcThrottle - s_throttle) * moveLerp;
    s_yaw += (rcYaw - s_yaw) * moveLerp;
    s_strafe += (rcStrafe - s_strafe) * moveLerp;

    s_pitch += (rcPitch - s_pitch) * poseLerp;
    s_roll += (rcRoll - s_roll) * poseLerp;

    // --- DEBUG LOGGING ---
    static unsigned long lastDebugTime = 0;
    bool shouldDebug = (now - lastDebugTime >= 1000);
    if (shouldDebug) {
        lastDebugTime = now;
        Serial.printf("[Gait] dt:%.3f rcT:%.2f sT:%.2f ", dt, rcThrottle, s_throttle);
    }

    // --- CONTINUOUS STATE LOGIC ---
    float moveSpeed = sqrt(s_throttle * s_throttle + s_yaw * s_yaw + s_strafe * s_strafe);
    if (moveSpeed > 1.0f) moveSpeed = 1.0f;
    
    float poseSpeed = sqrt(s_pitch * s_pitch + s_roll * s_roll);
    float activeInput = moveSpeed > poseSpeed ? moveSpeed : poseSpeed;

    // Advance the gait phase ONLY if we are commanding movement
    if (moveSpeed > 0.02f) { // tighter deadzone now that it's smoothed
        // Map stick magnitude (0..1) to a step cadence in Hz. A gamma curve boosts the
        // low end and a minimum floor keeps a light stick brisk, so the dog doesn't
        // struggle at low throttle. Tune in Config.
        float shaped = pow(moveSpeed, Config::GAIT_SPEED_GAMMA); // 0..1, low-end boosted
        float cadenceHz = Config::GAIT_MIN_HZ + shaped * (Config::GAIT_MAX_HZ - Config::GAIT_MIN_HZ);
        // Strafing steps faster than walking to keep the body balanced during the
        // lateral crab-walk. Blend the boost in proportional to how much of the input
        // is strafe vs forward/turn.
        float strafeFrac = moveSpeed > 0.001f ? (fabs(s_strafe) / moveSpeed) : 0.0f;
        if (strafeFrac > 1.0f) strafeFrac = 1.0f;
        cadenceHz *= (1.0f + strafeFrac * (Config::STRAFE_CADENCE - 1.0f));
        gaitPhase += dt * cadenceHz;
        if (gaitPhase >= 1.0f) gaitPhase -= 1.0f;
    } else {
        // When stopped, gently advance phase forward to the nearest resting posture (0.0 or 0.5)
        // so the legs finish their current step and touch the ground smoothly.
        if (gaitPhase > 0.01f && gaitPhase < 0.49f) {
            gaitPhase += dt * 0.5f;
            if (gaitPhase > 0.5f) gaitPhase = 0.5f;
        } else if (gaitPhase > 0.51f && gaitPhase < 0.99f) {
            gaitPhase += dt * 0.5f;
            if (gaitPhase > 1.0f) gaitPhase = 0.0f;
        } else {
            if (gaitPhase < 0.25f || gaitPhase > 0.75f) gaitPhase = 0.0f;
            else gaitPhase = 0.5f;
        }
    }

    // ==========================================
    // PID FADING LOGIC
    // Automatically disable auto-balance
    // when the joystick commands a walk or a pose.
    // ==========================================
    // disable this for now.
    // ==========================================
    if (activeInput > 0.05f) {
        pidMultiplier -= dt * 2.0f; 
    } else if (gaitPhase == 0.0f || gaitPhase == 0.5f) {
        pidMultiplier += dt * 1.0f; 
    }
    if (pidMultiplier < 0.0f) pidMultiplier = 0.0f;
    if (pidMultiplier > 1.0f) pidMultiplier = 1.0f;
    // pidMultiplier = 1;
    
    // Diagnostic: capture the commanded femur angle per leg so we can confirm the
    // firmware is sweeping BOTH sides equally (a symmetric gait must). If the log shows
    // the left femurs (FL/HL) sweeping like the right but they don't move on hardware,
    // the fault is the servo/linkage, not this code.
    float dbgFemur[4] = {0, 0, 0, 0};

    for (int i = 0; i < 4; i++) {
        float x = baseX;
        float y = baseY;
        float z = baseZ;

        // --- PITCH & ROLL (Manual + Auto-Balance Blending) ---
        // Apply an expo curve so small stick movements give fine control near center,
        // reaching full lean only near the extremes. Sensitivity/expo tunable in Config.
        float expoPitch = (1.0f - Config::MANUAL_EXPO) * s_pitch + Config::MANUAL_EXPO * (s_pitch * s_pitch * s_pitch);
        float expoRoll  = (1.0f - Config::MANUAL_EXPO) * s_roll  + Config::MANUAL_EXPO * (s_roll  * s_roll  * s_roll);
        float manualPitchOffset = expoPitch * Config::MANUAL_PITCH_RANGE;
        float manualRollOffset  = -expoRoll * Config::MANUAL_ROLL_RANGE; // Negated: roll stick was reversed

        float pitchOffset = manualPitchOffset;
        float rollOffset  = manualRollOffset;

        if (autoBalanceEnabled) {
            float errorPitch = imuPitch - 0.0f; // Target is flat
            float errorRoll  = imuRoll - 0.0f;

            if (fabs(errorPitch) < imuDeadband) errorPitch = 0.0f;
            if (fabs(errorRoll) < imuDeadband) errorRoll = 0.0f;

            float stabPitchOffset = 0.0f;
            float stabRollOffset  = 0.0f;

            if (pidEnabled) {
                // ACTIVE SUSPENSION PID
                integralPitch += errorPitch * dt;
                integralRoll  += errorRoll * dt;

                float maxIntegral = 20.0f;
                if (integralPitch > maxIntegral) integralPitch = maxIntegral;
                if (integralPitch < -maxIntegral) integralPitch = -maxIntegral;
                if (integralRoll > maxIntegral) integralRoll = maxIntegral;
                if (integralRoll < -maxIntegral) integralRoll = -maxIntegral;

                float derivativePitch = gyroPitchRate;
                float derivativeRoll  = gyroRollRate;

                stabPitchOffset = (kp * errorPitch) + (ki * integralPitch) + (kd * derivativePitch);
                stabRollOffset  = (kp * errorRoll) + (ki * integralRoll) + (kd * derivativeRoll);

                if (pidMultiplier == 0.0f) {
                    integralPitch = 0;
                    integralRoll = 0;
                }
            } else {
                // Pure proportional auto-balance
                stabPitchOffset = errorPitch * 1.0f; 
                stabRollOffset  = errorRoll * 1.0f;
            }

            // Blend: pidMultiplier = 1 means 100% auto-balance, pidMultiplier = 0 means 100% manual pose
            pitchOffset = (stabPitchOffset * pidMultiplier) + (manualPitchOffset * (1.0f - pidMultiplier));
            rollOffset  = (stabRollOffset * pidMultiplier)  + (manualRollOffset  * (1.0f - pidMultiplier));
        }

        // ------------------
        // PER-LEG KINEMATICS
        // ------------------
        // Stride shaping is defined per-gait in Config::GAITS (tune it there, not here).
        //   stepHeight - peak foot lift during swing (mm)
        //   stepLength - total stride reach (mm)
        //   liftShape  - 1.0 = smooth sine arc, <1.0 = flat-topped "marching" lift
        const Config::GaitParams& gait = Config::GAITS[(int)currentGaitType];
        float stepHeight = gait.stepHeight;
        float stepLength = gait.stepLength;
        float liftShape  = gait.liftShape;

        // Phase calculations based on GaitType
        float legPhase = gaitPhase;
        float swingRatio = gait.swingRatio;

        switch (currentGaitType) {
            case GaitType::WALK:
                // 1 leg in air at a time (75% stance)
                if (i == 0)      legPhase += 0.00f; // FL
                else if (i == 3) legPhase += 0.25f; // HR
                else if (i == 1) legPhase += 0.50f; // FR
                else if (i == 2) legPhase += 0.75f; // HL
                break;
            case GaitType::TROT:
                // Marching trot (Boston Dynamics "Spot" style): diagonal pairs.
                if (i == 1 || i == 2) 
					legPhase += 0.5f;
                break;
            case GaitType::BOUND:
                // Front/back pairs: hind legs out of phase with front.
                if (i == 2 || i == 3) legPhase += 0.5f;
                break;
        }

        if (legPhase >= 1.0f) legPhase -= 1.0f;

        if (i == 0 && shouldDebug) {
            Serial.printf("mSpd:%.2f gPh:%.2f lPh:%.2f ", moveSpeed, gaitPhase, legPhase);
        }

        // Apply offsets
        // Pitch: Front legs (0, 1) go up/down, Hind legs (2, 3) do opposite
        y += (i < 2) ? pitchOffset : -pitchOffset;

        // Roll: Left legs (0, 2) go up/down, Right legs (1, 3) do opposite
        y += (i % 2 == 0) ? rollOffset : -rollOffset;

        // Cat-walk posture: raise the hindquarters by extending the hind legs downward.
        // Applied symmetrically to both hind legs, so the body tilts nose-down but the
        // robot still tracks straight (no lateral push, no yaw). Legs stay straight.
        if (i >= 2) y -= Config::REAR_RAISE;


        // --- WALKING STRIDE (Only applies if moving) ---
        if (moveSpeed > 0.05f || gaitPhase > 0) {
            float swingProgress = 0.0f;
            float stanceProgress = 0.0f;

            if (legPhase < swingRatio) {
                swingProgress = legPhase / swingRatio; // 0 to 1
                // Raising sin() to a power < 1 flattens the top of the arc, so the foot
                // snaps up quickly, hangs high through mid-swing, then snaps back down.
                // liftShape = 1.0 reproduces the original gentle sinusoidal shuffle.
                y += pow(sin(swingProgress * PI), liftShape) * stepHeight;
            } else {
                stanceProgress = (legPhase - swingRatio) / (1.0f - swingRatio); // 0 to 1
            }

            // Direction & Turn Mixing
            // Throttle dictates forward/backward (Forward = negative X physical)
            float dx = -s_throttle; 
            // Strafe dictates left/right
            float dz = s_strafe;

            // Yaw dictates rotation (Add to left, subtract from right)
            if (i % 2 == 0) { dx -= s_yaw; } // Left legs
            else            { dx += s_yaw; } // Right legs

            // Forward / turn stride on X (unchanged).
            if (legPhase < swingRatio) {
                float move = -cos(swingProgress * PI); // -1 -> 1
                x += move * dx * (stepLength / 2.0f);
            } else {
                float move = cos(stanceProgress * PI);  // 1 -> -1
                x += move * dx * (stepLength / 2.0f);
            }

            // // --- Lateral crab-walk (strafe) on Z ---
            // // Net sideways translation comes from the planted (stance) feet all pushing
            // // in one consistent body-frame direction, which slides the body sideways.
            // // The cat-like look you asked for is added on top: the lifted (swing) foot
            // // tucks INWARD toward the body centerline, then plants and the leg pushes
            // // out. Strafe also runs at a higher cadence (STRAFE_CADENCE) to stay balanced.
            // if (fabs(dz) > 0.001f) {
            //     float strafeCmd = dz * Config::STRAFE_DIR_SIGN;
            //     // Outward Z direction for this leg (-Z is left): left legs out = -Z, right = +Z.
            //     float outwardSign = (i % 2 == 0) ? -1.0f : 1.0f;
            //     if (legPhase < swingRatio) {
            //         // Swing: tuck the lifted foot inward toward the centerline...
            //         z += -outwardSign * Config::STRAFE_INWARD * sin(swingProgress * PI) * fabs(strafeCmd);
            //         // ...and reposition the foothold in the travel direction.
            //         float move = -cos(swingProgress * PI); // -1 -> 1
            //         z += move * strafeCmd * (Config::STRAFE_PUSH / 2.0f);
            //     } else {
            //         // Stance: push to translate the body across.
            //         float move = cos(stanceProgress * PI); // 1 -> -1
            //         z += move * strafeCmd * (Config::STRAFE_PUSH / 2.0f);
            //     }
            // }
        }

        LegAngles angles = IKSolver::calculate(x, y, z, 0, 0, 0);

		if(shouldDebug)
        	dbgFemur[i] = angles.femur;

        servoController.setAngle(Config::LEGS[i].coxa, angles.coxa);
        servoController.setAngle(Config::LEGS[i].femur, angles.femur);
        servoController.setAngle(Config::LEGS[i].tibia, angles.tibia);
    }

    // Per-leg femur command summary (once/sec). Watch these while trotting: FL and HR
    // share a phase, FR and HL share the other, so over a cycle all four should sweep
    // through the SAME range. If they do but a left femur is still stuck, it's hardware.
    if (shouldDebug) {
        Serial.printf("[Femur cmd] FL:%.1f FR:%.1f HL:%.1f HR:%.1f\n",
                      dbgFemur[0], dbgFemur[1], dbgFemur[2], dbgFemur[3]);
    }
}
