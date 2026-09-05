#include "WebManager.h"
#include "WebInterface.h"
#include "Config.h"
#include <WiFi.h>
#include <ArduinoOTA.h>

/**
 * @brief Construct a new WebManager and binds to the RobotController on port 80.
 */
WebManager::WebManager(RobotController& robot) : robot(robot), server(80) {}

/**
 * @brief Attempts connection to the router and configures the HTTP routes.
 */
void WebManager::begin() {
    connectWiFi();
    setupOTA();
    setupRoutes();
    server.begin();
}

/**
 * @brief Polls the HTTP server to handle incoming client requests.
 * Must be called rapidly in the main loop to prevent request timeouts.
 */
void WebManager::update() {
    server.handleClient();
    ArduinoOTA.handle();
}

/**
 * @brief Blocks and attempts to connect to the configured SSID.
 */
void WebManager::connectWiFi() {
    Serial.print("Connecting to WiFi: ");
    Serial.println(Config::SSID);
    WiFi.mode(WIFI_STA);
    WiFi.begin(Config::SSID, Config::PASSWORD);

    while (WiFi.status() != WL_CONNECTED) {
        delay(500);
        Serial.print(".");
    }

    Serial.println("\nWiFi Connected!");
    Serial.print("Access the simulator at: http://");
    Serial.println(WiFi.localIP());
    
    // Tell the robot to update its display with the new IP
    robot.updateHardware(); 
}

/**
 * @brief Binds all URI endpoints to the specific handler methods.
 */
void WebManager::setupRoutes() {
    server.on("/", HTTP_GET, [this]() { handleRoot(); });
    server.on("/ik", HTTP_GET, [this]() { handleIK(); });
    server.on("/rc", HTTP_GET, [this]() { handleRC(); });
    server.on("/gait", HTTP_GET, [this]() { handleGait(); });
    server.on("/gait_type", HTTP_GET, [this]() { handleGaitType(); });
    server.on("/pose", HTTP_GET, [this]() { handlePose(); });
    server.on("/dance", HTTP_GET, [this]() { handleDance(); });
    server.on("/pid", HTTP_GET, [this]() { handlePID(); });
    server.on("/deadband", HTTP_GET, [this]() { handleDeadband(); });
    server.on("/calibrate", HTTP_GET, [this]() { handleCalibrate(); });
    server.on("/offset", HTTP_GET, [this]() { handleOffset(); });
    server.on("/toggle", HTTP_GET, [this]() { handleToggle(); });
    server.on("/state", HTTP_GET, [this]() { handleState(); });
}

/**
 * @brief Configures and starts the ArduinoOTA service.
 */
void WebManager::setupOTA() {
    ArduinoOTA.setHostname("askalbot-rc");
    // ArduinoOTA.setPassword("admin"); // Optional: set a password for OTA

    ArduinoOTA.onStart([]() {
        String type;
        if (ArduinoOTA.getCommand() == U_FLASH) {
            type = "sketch";
        } else {
            type = "filesystem";
        }
        Serial.println("Start updating " + type);
    });

    ArduinoOTA.onEnd([]() {
        Serial.println("\nEnd");
    });

    ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
        Serial.printf("Progress: %u%%\r", (progress / (total / 100)));
    });

    ArduinoOTA.onError([](ota_error_t error) {
        Serial.printf("Error[%u]: ", error);
        if (error == OTA_AUTH_ERROR) Serial.println("Auth Failed");
        else if (error == OTA_BEGIN_ERROR) Serial.println("Begin Failed");
        else if (error == OTA_CONNECT_ERROR) Serial.println("Connect Failed");
        else if (error == OTA_RECEIVE_ERROR) Serial.println("Receive Failed");
        else if (error == OTA_END_ERROR) Serial.println("End Failed");
    });

    ArduinoOTA.begin();
    Serial.println("OTA Service Started.");
}

/**
 * @brief Endpoint `/`. Sends the full `WebInterface.h` HTML/JS single-page app.
 */
void WebManager::handleRoot() { 
    server.send(200, "text/html", index_html); 
}

/**
 * @brief Endpoint `/pose` and `/ik`. Updates the permanent IK targets.
 */
void WebManager::handleIK() {
    float tx = 0, ty = -80, tz = 28;

    if (server.hasArg("x")) tx = server.arg("x").toFloat();
    if (server.hasArg("y")) ty = server.arg("y").toFloat();
    if (server.hasArg("z")) tz = server.arg("z").toFloat();

    robot.setIK(tx, ty, tz);
    server.send(200, "text/plain", "OK");
}

/**
 * @brief Endpoint `/rc`. Receives joystick vectors and applies them to the GaitController.
 */
void WebManager::handleRC() {
    float t = 0, y = 0, p = 0, r = 0, s = 0;
    if (server.hasArg("t")) t = server.arg("t").toFloat();
    if (server.hasArg("y")) y = server.arg("y").toFloat();
    if (server.hasArg("p")) p = server.arg("p").toFloat();
    if (server.hasArg("r")) r = server.arg("r").toFloat();
    if (server.hasArg("s")) s = server.arg("s").toFloat();

    robot.setRC(t, y, p, r, s);
    server.send(200, "text/plain", "OK");
}

void WebManager::handleGait() {
    if (server.hasArg("cmd")) {
        String cmd = server.arg("cmd");
        if (cmd == "stop") {
            robot.setRC(0, 0, 0, 0, 0);
            robot.setDance(RobotController::DanceId::NONE);
        }
        else if (cmd == "forward") robot.setRC(1.0, 0, 0, 0, 0);
        else if (cmd == "backward") robot.setRC(-1.0, 0, 0, 0, 0);
        else if (cmd == "strafe_left") robot.setRC(0, 0, 0, 0, Config::STRAFE_CMD_SPEED);
        else if (cmd == "strafe_right") robot.setRC(0, 0, 0, 0, -Config::STRAFE_CMD_SPEED);
        else if (cmd == "rotate_left") robot.setRC(0, -Config::ROT_CMD_SPEED, 0, 0, 0);
        else if (cmd == "rotate_right") robot.setRC(0, Config::ROT_CMD_SPEED, 0, 0, 0);
    }
    server.send(200, "text/plain", "OK");
}

void WebManager::handleGaitType() {
    if (server.hasArg("type")) {
        int t = server.arg("type").toInt();
        if (t >= 0 && t <= 2) {
            robot.setGaitType((GaitType)t);
            server.send(200, "text/plain", "Gait Type Set");
            return;
        }
    }
    server.send(400, "text/plain", "Bad Args");
}

void WebManager::handlePose() {
    // Named static poses: idle, sit, power_down, power_up.
    if (server.hasArg("name")) {
        String name = server.arg("name");
        if (name == "idle")            robot.setPose(RobotController::PoseId::IDLE);
        else if (name == "sit")        robot.setPose(RobotController::PoseId::SIT);
        else if (name == "power_down") robot.setPose(RobotController::PoseId::POWER_DOWN);
        else if (name == "power_up")   robot.setPose(RobotController::PoseId::POWER_UP);
        else { server.send(400, "text/plain", "Unknown pose"); return; }
        server.send(200, "text/plain", "OK");
        return;
    }
    server.send(400, "text/plain", "Bad Args");
}

void WebManager::handleDance() {
    if (server.hasArg("name")) {
        String name = server.arg("name");
        if (name == "bobbing")       robot.setDance(RobotController::DanceId::BOBBING);
        else if (name == "shoulder") robot.setDance(RobotController::DanceId::SHOULDER);
        else { server.send(400, "text/plain", "Unknown dance"); return; }
        server.send(200, "text/plain", "OK");
        return;
    }
    server.send(400, "text/plain", "Bad Args");
}

void WebManager::handlePID() {
    if (server.hasArg("p") && server.hasArg("i") && server.hasArg("d")) {
        float p = server.arg("p").toFloat();
        float i = server.arg("i").toFloat();
        float d = server.arg("d").toFloat();
        robot.setPID(p, i, d);
        server.send(200, "text/plain", "PID OK");
    } else {
        server.send(400, "text/plain", "Bad Args");
    }
}

void WebManager::handleDeadband() {
    if (server.hasArg("v")) {
        float db = server.arg("v").toFloat();
        robot.setIMUDeadband(db);
        server.send(200, "text/plain", "Deadband OK");
    } else {
        server.send(400, "text/plain", "Bad Args");
    }
}

void WebManager::handleCalibrate() {
    robot.calibrateIMU();
    server.send(200, "text/plain", "OK");
}

void WebManager::handleOffset() {
    if (server.hasArg("leg") && server.hasArg("joint") && server.hasArg("val")) {
        int leg = server.arg("leg").toInt();
        int joint = server.arg("joint").toInt();
        float val = server.arg("val").toFloat();
        robot.setLogicalOffset(leg, joint, val);
    }
    server.send(200, "text/plain", "OK");
}

void WebManager::handleToggle() {
    if (server.hasArg("ab") && server.hasArg("pid")) {
        bool ab = (server.arg("ab") == "1");
        bool pid = (server.arg("pid") == "1");
        robot.setToggles(ab, pid);
    }
    server.send(200, "text/plain", "OK");
}

/**
 * @brief Endpoint `/state`. Returns a JSON string containing current physical telemetry.
 * Used by the WebGL canvas to sync the 3D model with reality.
 */
void WebManager::handleState() {
    String json = "{";
    
    json += "\"ik\":[" + String(robot.getTX()) + "," + String(robot.getTY()) + "," + String(robot.getTZ()) + "],";
    json += "\"ab\":" + String(robot.getAutoBalance() ? "true" : "false") + ",";
    json += "\"pid_en\":" + String(robot.getPIDEnabled() ? "true" : "false") + ",";
    json += "\"pid\":[" + String(robot.getKp()) + "," + String(robot.getKi()) + "," + String(robot.getKd()) + "],";
    json += "\"db\":" + String(robot.getDeadband()) + ",";

    json += "\"offsets\":[";
    for (int leg = 0; leg < 4; leg++) {
        json += "[";
        for (int joint = 0; joint < 3; joint++) {
            json += String(robot.getLogicalOffset(leg, joint));
            if (joint < 2) json += ",";
        }
        json += "]";
        if (leg < 3) json += ",";
    }
    json += "]}";
    
    server.send(200, "application/json", json);
}
