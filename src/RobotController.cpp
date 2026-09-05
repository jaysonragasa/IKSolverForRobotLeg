#include <Arduino.h>
#include "RobotController.h"
#include "Config.h"
#include <WiFi.h>

/**
 * @brief Construct a new RobotController, initializing subsystem references
 * and zeroing out the initial IK pose.
 */
RobotController::RobotController() 
    : gaitController(servoController),
      tX(Config::DEFAULT_IK_X), tY(Config::DEFAULT_IK_Y), tZ(Config::DEFAULT_IK_Z) {}

/**
 * @brief System boot sequence. Initializes I2C, starts all hardware managers,
 * and restores the exact previous state and calibration from NVS.
 */
void RobotController::begin() {
    // Start I2C explicitly on pins 21/22
    Wire.begin(21, 22);
    //Wire.begin(6, 7);

    // Explicitly start I2C on pins 21 and 22 for ESP32
    // Wire.begin(21, 22); is already called inside imuManager.init() now, 
    // but doing it here or there is fine.
    // imuManager.init();

    // delay(1500);
    
    Wire.setClock(400000); // Fast I2C for faster OLED updates
    Serial.println("displayManager.begin().");
    displayManager.begin();

    // delay(1500);

    Serial.println("servoController.begin()");
    servoController.begin();

    // CRITICAL FIX: Adafruit libraries (OLED and PWM) call Wire.begin() internally 
    // without arguments. On ESP32-S3, this resets the I2C pins back to default!
    // We MUST force them back to 6 and 7 here after all libraries have initialized.
    Wire.begin(6, 7);

    // delay(1500);

    // Load IK Target Pose
    Serial.println("read default ik values");
    preferences.begin("robot", false);
    tX = preferences.getFloat("ik_tx", Config::DEFAULT_IK_X);
    tY = preferences.getFloat("ik_ty", Config::DEFAULT_IK_Y);
    tZ = preferences.getFloat("ik_tz", Config::DEFAULT_IK_Z);

    // Load PID values from NVS
    Serial.println("read default PID values.");
    float p = preferences.getFloat("pid_p", 1.0f);
    float i = preferences.getFloat("pid_i", 0.0f);
    float d = preferences.getFloat("pid_d", 0.0f);
    gaitController.setPID(p, i, d);

    Serial.println("read default IMU deadband.");
    float db = preferences.getFloat("imu_db", 0.0f);
    gaitController.setIMUDeadband(db);

    Serial.println("read ab_en default value.");
    bool ab = preferences.getBool("ab_en", false);

    Serial.println("read pid_en default value.");
    bool pidEn = preferences.getBool("pid_en", false);
    gaitController.setToggles(ab, pidEn);

    // Load Logical Offsets
    Serial.println("Loading logical offsets.");
    for (int i = 0; i < 4; i++) {
        String prefix = "off_l" + String(i);
        
        float coxaOff = preferences.getFloat((prefix + "_c").c_str(), 0.0f);
        servoController.setOffset(Config::LEGS[i].coxa, coxaOff);

        float femurOff = preferences.getFloat((prefix + "_f").c_str(), 0.0f);
        servoController.setOffset(Config::LEGS[i].femur, femurOff);

        float tibiaOff = preferences.getFloat((prefix + "_t").c_str(), 0.0f);
        servoController.setOffset(Config::LEGS[i].tibia, tibiaOff);
    }

    Serial.println("ALL loaded and read. Standup.");
    updateHardware(); // Initial pose
}

/**
 * @brief The primary execution loop. Must be called rapidly.
 * Polls sensors, feeds the physics engine, and manages OLED telemetry.
 */
void RobotController::update() {
    imuManager.update();
    
    // Pass the calculated absolute body orientation down to the physics engine
    // Serial.println("RobotController::update()");
    // Serial.print("pitch: ");
    // Serial.print(imuManager.getPitch());
    // Serial.print("roll: ");
    // Serial.println(imuManager.getRoll());
    
    gaitController.setIMU(imuManager.getPitch(), imuManager.getRoll());
    gaitController.setIMUGyro(imuManager.getGyroPitchRate(), imuManager.getGyroRollRate());

    if (poseActive) {
        // STATIC POSE HOLD: smoothly interpolate each leg to its pose target and
        // command it directly, bypassing the gait engine.
        for (int i = 0; i < 4; i++) {
            poseCurrent[i].x += (poseTarget[i].x - poseCurrent[i].x) * Config::POSE_LERP;
            poseCurrent[i].y += (poseTarget[i].y - poseCurrent[i].y) * Config::POSE_LERP;
            poseCurrent[i].z += (poseTarget[i].z - poseCurrent[i].z) * Config::POSE_LERP;

            LegAngles angles = IKSolver::calculate(
                poseCurrent[i].x, poseCurrent[i].y, poseCurrent[i].z, 0, 0, 0);
            servoController.setAngle(Config::LEGS[i].coxa, angles.coxa);
            servoController.setAngle(Config::LEGS[i].femur, angles.femur);
            servoController.setAngle(Config::LEGS[i].tibia, angles.tibia);
            currentAngles[i] = angles;
        }
    } else {
        if (currentDance != DanceId::NONE) {
            float timeSec = millis() / 1000.0f;
            if (currentDance == DanceId::BOBBING) {
                gaitController.setRC(0, 0, sin(timeSec * 6.0f), 0, 0);
            } else if (currentDance == DanceId::SHOULDER) {
                gaitController.setRC(0, 0, 0, sin(timeSec * 6.0f), 0);
            }
        }
        gaitController.update(tX, tY, tZ);
    }

    // Track Loop Hz and update OLED every 1 second
    frameCount++;
    uint32_t now = millis();
    if (now - lastDisplayUpdate >= 1000) {
        loopHz = (float)frameCount / ((now - lastDisplayUpdate) / 1000.0f);
        uint32_t freeRam = ESP.getFreeHeap();
        bool isConnected = (WiFi.status() == WL_CONNECTED);
        
        displayManager.update(loopHz, freeRam, isConnected, WiFi.localIP().toString().c_str());
        
        frameCount = 0;
        lastDisplayUpdate = now;
    }
}

void RobotController::setIK(float tx, float ty, float tz) {
    tX = tx; tY = ty; tZ = tz;
    preferences.putFloat("ik_tx", tx);
    preferences.putFloat("ik_ty", ty);
    preferences.putFloat("ik_tz", tz);
}

void RobotController::setRC(float t, float y, float p, float r, float s) {
    // Any non-zero movement/pose command releases a held static pose and hands
    // control back to the gait engine, and stops any active dance.
    if (t != 0.0f || y != 0.0f || p != 0.0f || r != 0.0f || s != 0.0f) {
        poseActive = false;
        currentDance = DanceId::NONE;
    }
    gaitController.setRC(t, y, p, r, s);
}

void RobotController::setPID(float p, float i, float d) {
    preferences.putFloat("pid_p", p);
    preferences.putFloat("pid_i", i);
    preferences.putFloat("pid_d", d);
    gaitController.setPID(p, i, d);
}

void RobotController::setIMUDeadband(float db) {
    preferences.putFloat("imu_db", db);
    gaitController.setIMUDeadband(db);
}

void RobotController::setToggles(bool autoBal, bool pidEn) {
    gaitController.setToggles(autoBal, pidEn);
    preferences.putBool("ab_en", autoBal);
    preferences.putBool("pid_en", pidEn);
}

void RobotController::setGaitType(GaitType type) {
    gaitController.setGaitType(type);
}

void RobotController::setPose(PoseId pose) {
    // Select the target stance. POWER_UP and IDLE share the idle standing pose.
    const Config::BodyPose* bp = &Config::POSE_IDLE;
    switch (pose) {
        case PoseId::IDLE:       bp = &Config::POSE_IDLE; break;
        case PoseId::POWER_UP:   bp = &Config::POSE_IDLE; break;
        case PoseId::SIT:        bp = &Config::POSE_SIT;  break;
        case PoseId::POWER_DOWN: bp = &Config::POSE_FOLD; break;
    }

    // Seed poseCurrent from the last commanded angles' target on first entry so the
    // transition starts from where the legs already are, not from a jump.
    if (!poseActive) {
        for (int i = 0; i < 4; i++) {
            poseCurrent[i] = { tX, tY, tZ };
        }
    }

    for (int i = 0; i < 4; i++) {
        poseTarget[i] = bp->legs[i];
    }

    // Stop any locomotion so the static pose isn't fought by the gait engine.
    gaitController.setRC(0, 0, 0, 0, 0);
    currentDance = DanceId::NONE;
    poseActive = true;
}

void RobotController::setDance(DanceId dance) {
    currentDance = dance;
    if (dance != DanceId::NONE) {
        poseActive = false;
        gaitController.setRC(0, 0, 0, 0, 0);
    }
}

void RobotController::setLogicalOffset(int leg, int joint, float offset) {
    uint8_t pin = 0;
    String suffix = "";
    if (joint == 0) { pin = Config::LEGS[leg].coxa; suffix = "_c"; }
    else if (joint == 1) { pin = Config::LEGS[leg].femur; suffix = "_f"; }
    else if (joint == 2) { pin = Config::LEGS[leg].tibia; suffix = "_t"; }

    servoController.setOffset(pin, offset);
    String key = "off_l" + String(leg) + suffix;
    preferences.putFloat(key.c_str(), offset);
}

float RobotController::getLogicalOffset(int leg, int joint) {
    String suffix = "";
    if (joint == 0) suffix = "_c";
    else if (joint == 1) suffix = "_f";
    else if (joint == 2) suffix = "_t";
    
    String key = "off_l" + String(leg) + suffix;
    return preferences.getFloat(key.c_str(), 0.0f);
}

void RobotController::calibrateIMU() {
    imuManager.calibrate();
}

/**
 * @brief Bypasses the GaitController and instantly computes Inverse Kinematics
 * for the current target coordinates. Used primarily during startup or static posing.
 */
void RobotController::updateHardware() {
    LegAngles angles = IKSolver::calculate(tX, tY, tZ, 0, 0, 0);

    for (int i = 0; i < 4; i++) {
        servoController.setAngle(Config::LEGS[i].coxa, angles.coxa);
        servoController.setAngle(Config::LEGS[i].femur, angles.femur);
        servoController.setAngle(Config::LEGS[i].tibia, angles.tibia);
        currentAngles[i] = angles;
    }
}

float RobotController::getCoxaAngle(int legIndex) const { return currentAngles[legIndex].coxa; }
float RobotController::getFemurAngle(int legIndex) const { return currentAngles[legIndex].femur; }
float RobotController::getTibiaAngle(int legIndex) const { return currentAngles[legIndex].tibia; }
