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

    // --- CONTINUOUS STATE LOGIC ---
    float moveSpeed = sqrt(s_throttle * s_throttle + s_yaw * s_yaw + s_strafe * s_strafe);
    if (moveSpeed > 1.0f) moveSpeed = 1.0f;
    
    float poseSpeed = sqrt(s_pitch * s_pitch + s_roll * s_roll);
    float activeInput = moveSpeed > poseSpeed ? moveSpeed : poseSpeed;

    // Advance the gait phase ONLY if we are commanding movement
    if (moveSpeed > 0.02f) { // tighter deadzone now that it's smoothed
        gaitPhase += dt * moveSpeed * 2.0f; // max 2 cycles per sec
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
    if (activeInput > 0.05f) {
        pidMultiplier -= dt * 2.0f; 
    } else if (gaitPhase == 0.0f || gaitPhase == 0.5f) {
        pidMultiplier += dt * 1.0f; 
    }
    if (pidMultiplier < 0.0f) pidMultiplier = 0.0f;
    if (pidMultiplier > 1.0f) pidMultiplier = 1.0f;
    
    for (int i = 0; i < 4; i++) {
        float x = baseX;
        float y = baseY;
        float z = baseZ;

        // --- PITCH & ROLL (Manual + Auto-Balance Blending) ---
        float manualPitchOffset = s_pitch * 40.0f; // Pitch max 40mm
        float manualRollOffset  = s_roll * 40.0f;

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
        float stepHeight = 15.0f;
        float stepLength = 80.0f;
        
        // Phase calculations based on GaitType
        float legPhase = gaitPhase;
        float swingRatio = 0.5f;

        switch (currentGaitType) {
            case GaitType::WALK:
                swingRatio = 0.25f; // 1 leg in air at a time (75% stance)
                if (i == 0)      legPhase += 0.00f; // FL
                else if (i == 3) legPhase += 0.25f; // HR
                else if (i == 1) legPhase += 0.50f; // FR
                else if (i == 2) legPhase += 0.75f; // HL
                break;
            case GaitType::TROT:
                swingRatio = 0.50f; // Diagonal pairs
                if (i == 1 || i == 2) legPhase += 0.5f;
                break;
            case GaitType::PACE:
                swingRatio = 0.50f; // Lateral pairs
                if (i == 1 || i == 3) legPhase += 0.5f; // Right legs out of phase with Left
                break;
            case GaitType::BOUND:
                swingRatio = 0.50f; // Front/Back pairs
                if (i == 2 || i == 3) legPhase += 0.5f; // Hind legs out of phase with Front
                break;
        }

        if (legPhase >= 1.0f) legPhase -= 1.0f;

        // Apply offsets
        // Pitch: Front legs (0, 1) go up/down, Hind legs (2, 3) do opposite
        y += (i < 2) ? pitchOffset : -pitchOffset;

        // Roll: Left legs (0, 2) go up/down, Right legs (1, 3) do opposite
        y += (i % 2 == 0) ? rollOffset : -rollOffset;


        // --- WALKING STRIDE (Only applies if moving) ---
        if (moveSpeed > 0.05f || gaitPhase > 0) {
            float swingProgress = 0.0f;
            float stanceProgress = 0.0f;

            if (legPhase < swingRatio) {
                swingProgress = legPhase / swingRatio; // 0 to 1
                y += sin(swingProgress * PI) * stepHeight;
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

            // Apply calculated vector dynamically based on stance/swing phase
            if (legPhase < swingRatio) {
                // Swing phase: move from -1 to 1 smoothly
                float move = -cos(swingProgress * PI); 
                x += move * dx * (stepLength / 2.0f);
                z += move * dz * (stepLength / 2.0f);
            } else {
                // Stance phase: move from 1 to -1 smoothly
                float move = cos(stanceProgress * PI); 
                x += move * dx * (stepLength / 2.0f);
                z += move * dz * (stepLength / 2.0f);
            }

            // Cheetah Centerline Tracking (Cat Walk)
            float catWalkZ = 0;
            if (legPhase < swingRatio) {
                catWalkZ = sin(swingProgress * PI) * 15.0f; // swing out 15mm
            } else {
                catWalkZ = -sin(stanceProgress * PI) * 20.0f; // track in 20mm
            }
            
            // Mirror the Z tracking so legs move symmetrically relative to the chassis
            float sideMult = (i % 2 == 0) ? 1.0f : -1.0f; 
            z += catWalkZ * sideMult;
            
            // Shoulder / Spine Flexion (Pogo Bounce)
            // Completely disabled because at high speeds, this pushed the target Y
            // deeply negative, extending the leg into the ground during swing,
            // which caused negative clearance and propelled the robot backward.
            // float flexY = (cos(legPhase * 2.0f * PI) - 1.0f) * 10.0f * moveSpeed; 
            // y += flexY;
        }

        LegAngles angles = IKSolver::calculate(x, y, z, 0, 0, 0);
        servoController.setAngle(Config::LEGS[i].coxa, angles.coxa);
        servoController.setAngle(Config::LEGS[i].femur, angles.femur);
        servoController.setAngle(Config::LEGS[i].tibia, angles.tibia);
    }
}
