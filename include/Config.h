#pragma once

#include <Arduino.h>

/**
 * @namespace Config
 * @brief Contains all static hardware definitions, Wi-Fi credentials,
 * physical chassis measurements, and default servo mapping calibrations.
 */
namespace Config {
    // --- WiFi Configuration ---
    constexpr const char* SSID = "corp-wifi";
    constexpr const char* PASSWORD = "1nf1ni8m@InF0r";

    // --- Hardware Setup ---
    constexpr uint16_t SERVO_MIN = 150;
    constexpr uint16_t SERVO_MAX = 600;
    constexpr uint16_t SERVO_FREQ = 50;

    /**
     * @struct LegPins
     * @brief Maps the 3 joints of a leg to their physical PCA9685 pin indices.
     */
    struct LegPins {
        uint8_t coxa;   ///< Pin index for Shoulder Yaw
        uint8_t femur;  ///< Pin index for Shoulder Pitch
        uint8_t tibia;  ///< Pin index for Knee Pitch
    };

    // --- Logical-to-Physical Pin Mapping ---
    // The physics engine iterates legs 0 through 3 (FL, FR, HL, HR).
    // This matrix abstracts the messy reality of physical wiring.
    // Instead of forcing the builder to meticulously route wires sequentially into the PCA9685,
    // they can plug the legs into whichever pin groups are physically closest or easiest to route.
    // The software dynamically looks up the target pin here.
    //
    // Previously, the logical expectation was sequential:
    // FL={0,1,2}, FR={4,5,6}, HL={8,9,10}, HR={12,13,14}
    // 
    // The current physical reality is mapped below:
    constexpr LegPins LEGS[4] = {
        {8, 9, 10},   // Front-Left  (Physical Group 3)
        {12, 13, 14},    // Front-Right (Physical Group 2)
        {4, 5, 6}, // Hind-Left   (Physical Group 4)
        {0, 1, 2}     // Hind-Right  (Physical Group 1)
    };

    /**
     * @struct ServoCalib
     * @brief Stores the physical bounds and hardware calibration for a single servo.
     */
    struct ServoCalib {
        float maxAngle; ///< Physical geometric limit of the servo
        int8_t invert;  ///< 1 for normal rotation, -1 for mirrored rotation
        int8_t enabled; ///< 1 to actively drive PWM, 0 to shut off power (go limp)
        float offset;   ///< Hardcoded physical spline offset in degrees
    };

    /**
     * @struct LegCalib
     * @brief Groups the 3 joint calibrations for a single leg.
     */
    struct LegCalib {
        ServoCalib coxa;  ///< Calibration for Coxa joint
        ServoCalib femur; ///< Calibration for Femur joint
        ServoCalib tibia; ///< Calibration for Tibia joint
    };

    // --- Servo Calibration ---
    // Mapped by Leg, NOT by Pin! You can freely change the LEGS pin mapping above,
    // and the calibrations will automatically follow the correct leg.
    constexpr LegCalib LEG_CALIBRATIONS[4] = {
        // Front-Left
        { 
            {148.0f, -1, 1, 0.0f}, // Coxa
            {148.0f,  1, 1, 0.0f}, // Femur
            {149.0f, -1, 1, 0.0f}  // Tibia
        },
        // Front-Right
        { 
            {148.0f,  1, 1, 0.0f}, // Coxa
            {147.0f,  -1, 1, 0.0f}, // Femur
            {147.0f,  -1, 1, 0.0f}  // Tibia
        },
        // Hind-Left
        { 
            {149.0f,  1, 1, 0.0f}, // Coxa
            {148.0f,  1, 1, 0.0f}, // Femur
            {149.0f, -1, 1, 0.0f}  // Tibia
        },
        // Hind-Right
        { 
            {148.0f, -1, 1, 0.0f}, // Coxa
            {149.0f, -1, 1, 0.0f}, // Femur
            {149.0f,  1, 1, 0.0f}  // Tibia
        }
    };

    // --- Link Lengths (mm) ---
    constexpr float L_COXA = 28.0f;
    constexpr float L_FEMUR = 50.0f;
    constexpr float L_TIBIA = 72.0f;

    // --- Default IK Pose (mm) ---
    // The resting foot target used on first boot (before any NVS-saved pose exists) and
    // as the fallback when NVS is empty. See Kinematics for the coordinate convention:
    // -X forward, -Y toward ground, -Z left.
    constexpr float DEFAULT_IK_X = 20.0f;
    constexpr float DEFAULT_IK_Y = -110.0f;
    constexpr float DEFAULT_IK_Z = 30.0f;

    /**
     * @struct FootTarget
     * @brief A single leg's foot target in leg-local mm (see Kinematics for axes).
     */
    struct FootTarget { float x, y, z; };

    /**
     * @struct BodyPose
     * @brief A full static stance: one foot target per leg, indexed 0=FL,1=FR,2=HL,3=HR.
     */
    struct BodyPose { FootTarget legs[4]; };

    // --- Named Static Poses ---
    // Foot targets in mm. Convention: -X forward, -Y toward ground (more negative = taller
    // stance), -Z left. Y closer to 0 folds the leg / lowers the body. Tune on hardware.

    // IDLE / POWER UP: normal standing stance (all legs at the default pose).
    constexpr BodyPose POSE_IDLE = {{
        {DEFAULT_IK_X, DEFAULT_IK_Y, DEFAULT_IK_Z}, // FL
        {DEFAULT_IK_X, DEFAULT_IK_Y, DEFAULT_IK_Z}, // FR
        {DEFAULT_IK_X, DEFAULT_IK_Y, DEFAULT_IK_Z}, // HL
        {DEFAULT_IK_X, DEFAULT_IK_Y, DEFAULT_IK_Z}  // HR
    }};

    // SIT: front legs stay standing, hind legs fold under the body (rear drops).
    constexpr BodyPose POSE_SIT = {{
        {DEFAULT_IK_X, DEFAULT_IK_Y, DEFAULT_IK_Z}, // FL - stand
        {DEFAULT_IK_X, DEFAULT_IK_Y, DEFAULT_IK_Z}, // FR - stand
        {-25.0f, -55.0f, DEFAULT_IK_Z},             // HL - folded forward/under
        {-25.0f, -55.0f, DEFAULT_IK_Z}              // HR - folded forward/under
    }};

    // POWER DOWN: fold all legs and lower the body toward the ground (compact crouch).
    // Torque stays on to hold the fold; it does not go limp.
    constexpr BodyPose POSE_FOLD = {{
        {0.0f, -48.0f, 40.0f}, // FL
        {0.0f, -48.0f, 40.0f}, // FR
        {0.0f, -48.0f, 40.0f}, // HL
        {0.0f, -48.0f, 40.0f}  // HR
    }};

    // How fast static poses transition (per-tick lerp factor, 0..1). Lower = slower/smoother.
    constexpr float POSE_LERP = 0.08f;

    // --- Manual Pose Sensitivity ---
    // Maximum body lean (mm) at full pitch/roll stick deflection. The full range is only
    // reached near the stick extremes; the response is shaped by MANUAL_EXPO below.
    constexpr float MANUAL_PITCH_RANGE = 35.0f;
    constexpr float MANUAL_ROLL_RANGE  = 35.0f;

    // Expo (response curve) for the pitch/roll sticks, 0..1.
    //   0.0 = linear (twitchy near center; a little stick = a lot of tilt)
    //   1.0 = fully cubic (very soft near center, sharp only at the extremes)
    // Blended as: out = (1-e)*x + e*x^3, preserving the -1..1 range.
    constexpr float MANUAL_EXPO = 0.25f;

    // --- Macro Button Command Speeds ---
    // Magnitude sent by the ROT-L/R and STR-L/R web buttons (0..1). The original was
    // full-scale (1.0); these are dialed to ~50% for finer, calmer control.
    constexpr float ROT_CMD_SPEED    = 0.5f;
    constexpr float STRAFE_CMD_SPEED = 0.5f;

    // --- Strafe (Lateral Crab-Walk) Tuning ---
    // Strafing is a distinct lateral gait: the swing foot lifts and shifts INWARD toward
    // the body centerline, plants, then pushes OUTWARD during stance to translate the
    // body sideways. It runs faster than the forward gait to stay balanced.
    constexpr float STRAFE_INWARD   = 100.0f; // lateral inward shift during swing (mm)
    constexpr float STRAFE_PUSH     = 35.0f; // lateral push during stance (mm) -> body slide
    constexpr float STRAFE_CADENCE  = 2.2f;  // multiplier on step cadence while strafing (faster)
    // Direction sign for lateral motion. Flip to -1 if strafe goes the wrong way on hardware.
    constexpr float STRAFE_DIR_SIGN = -1.0f;

    // --- Cat-Walk Posture ---
    // Raises the hindquarters relative to the front for a "cat walk" stance, while the
    // legs stay straight and the robot still tracks in a straight line. This is a body
    // posture (extends the hind legs downward by this many mm), NOT a lateral motion.
    // Applied symmetrically to both hind legs so it does not induce any curve/yaw.
    // 0.0 = level body. Positive = rear raised. Tune on hardware.
    constexpr float REAR_RAISE = 0.0f;

    /**
     * @struct GaitParams
     * @brief Per-gait stride shaping used by GaitController::update().
     */
    struct GaitParams {
        float swingRatio; ///< Fraction of the cycle a leg spends in the air (0-1)
        float stepHeight; ///< Peak foot lift during swing (mm)
        float stepLength; ///< Total stride reach (mm)
        float liftShape;  ///< Swing vertical profile: 1.0 = smooth sine arc,
                          ///< <1.0 = flat-topped "marching" lift (foot hangs high mid-swing)
    };

    // --- Gait Speed / Throttle Response ---
    // Step cadence (how fast the legs cycle) as a function of stick magnitude.
    // The engine maps throttle 0..1 to a cadence between MIN and MAX Hz, shaped by
    // GAMMA so a light stick still produces a brisk, usable walking speed instead of
    // a slow struggle.
    //   GAIT_MIN_HZ  - cadence at the smallest non-zero input (the "floor")
    //   GAIT_MAX_HZ  - cadence at full stick
    //   GAIT_SPEED_GAMMA - <1.0 boosts the low end (0.5 = strong boost, 1.0 = linear)
    constexpr float GAIT_MIN_HZ = 1.2f;
    constexpr float GAIT_MAX_HZ = 4.0f;
    constexpr float GAIT_SPEED_GAMMA = 0.55f;

    // --- Gait Tuning ---
    // Indexed by GaitType (WALK=0, TROT=1, BOUND=2). Tune the feel of each
    // gait here without touching the physics engine.
    //
    // TROT is tuned as a Boston Dynamics "Spot"-style marching trot: tall, crisp foot
    // lift that holds high through mid-swing, with a shorter, more deliberate stride.
    constexpr GaitParams GAITS[3] = {
        // swingRatio, stepHeight, stepLength, liftShape
        {0.25f, 15.0f, 80.0f, 1.00f}, // WALK  - creep, one leg airborne, gentle arc
        {0.50f, 15.0f, 30.0f, 0.55f}, // TROT  - marching trot (Spot-style)
        {0.50f, 15.0f, 80.0f, 1.00f}  // BOUND - front/back pairs, gentle arc
    };

    // --- OLED Setup ---
    constexpr uint8_t SCREEN_WIDTH = 128;
    constexpr uint8_t SCREEN_HEIGHT = 64;
    constexpr int8_t OLED_RESET = -1;
}
