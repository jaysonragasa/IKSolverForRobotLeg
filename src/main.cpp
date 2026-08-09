#include <Arduino.h>
#include "RobotController.h"
#include "WebManager.h"

// Instantiate the global managers
RobotController robot;
WebManager webManager(robot);

void setup() {
    Serial.begin(115200);
    delay(2000); // CRITICAL: Wait for PCA9685 and power supply to stabilize before sending I2C commands

    // Initialize hardware (I2C, Servos, OLED, initial pose)
    robot.begin();

    // Initialize networking (WiFi, HTTP routes)
    webManager.begin();
}

void loop() {
    // Process incoming HTTP requests
    webManager.update();

    // Process procedural animation updates
    robot.update();

    delay(10);
}