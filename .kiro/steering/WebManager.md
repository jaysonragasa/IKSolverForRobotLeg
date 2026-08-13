---
inclusion: fileMatch
fileMatchPattern: ['**/WebManager.*', '**/WebInterface.h']
---

# WebManager — Deep Reference

**Files:** `src/WebManager.cpp`, `include/WebManager.h`, `include/WebInterface.h` (the UI)
**Role:** The network/control layer. Manages Wi-Fi, serves the single-page Web UI, exposes a
JSON HTTP control API, and handles wireless (OTA) firmware updates. It contains **no robot
logic** — it parses requests and forwards them to the injected `RobotController`.
**Driven by:** `main.cpp` (`webManager.begin()` once, `webManager.update()` every loop).

---

## 1. Construction & wiring

```cpp
WebManager(RobotController& robot) : robot(robot), server(80) {}
```
Holds a reference to the `RobotController` and an `WebServer` on **port 80**. All handlers are
thin adapters over `robot.*` setters/getters.

---

## 2. Lifecycle

### `begin()`
```cpp
connectWiFi();   // blocks until associated
setupOTA();      // register ArduinoOTA callbacks
setupRoutes();   // bind URIs → handlers
server.begin();  // start listening
```

### `update()` (every main loop)
```cpp
server.handleClient();   // service one pending HTTP request
ArduinoOTA.handle();     // service OTA
```
Both must be polled frequently — a blocked loop stalls HTTP and OTA. This is why the rest of
the firmware avoids long `delay()` calls.

### `connectWiFi()`
STA mode, `WiFi.begin(Config::SSID, Config::PASSWORD)`, then a **blocking** `while` loop until
`WL_CONNECTED`, printing dots. On success it logs the IP and calls `robot.updateHardware()` so
the OLED/pose reflect the new connection.

> **⚠️ Blocking boot:** if the configured Wi-Fi is unavailable, `connectWiFi()` blocks forever
> and the robot never reaches its control loop. For field robustness, consider a timeout +
> SoftAP fallback. Today it assumes the network is present.

### `setupOTA()`
Hostname `askalbot-rc`. Registers `onStart/onEnd/onProgress/onError` callbacks that log to
serial. The OTA password line is present but **commented out** (see security note).

---

## 3. HTTP API (all `HTTP_GET`)

Bound in `setupRoutes()`; each is a lambda that calls the matching handler.

| Route | Handler | Args | Action on RobotController |
|-------|---------|------|---------------------------|
| `/` | `handleRoot` | — | Serves `index_html` (the SPA from `WebInterface.h`) |
| `/ik` | `handleIK` | `x,y,z` | `setIK` — persistent pose (defaults 0,−80,28) |
| `/rc` | `handleRC` | `t,y,p,r,s` | `setRC` — live joystick vector |
| `/gait` | `handleGait` | `cmd` | Maps a named command to a fixed `setRC` vector |
| `/gait_type` | `handleGaitType` | `type` (0–2) | `setGaitType((GaitType)type)` — WALK=0, TROT=1, BOUND=2 |
| `/pose` | `handlePose` | `name` | Named static pose: `idle`, `sit`, `power_up`, `power_down` → `setPose(...)` |
| `/pid` | `handlePID` | `p,i,d` | `setPID` |
| `/deadband` | `handleDeadband` | `v` | `setIMUDeadband` |
| `/calibrate` | `handleCalibrate` | — | `calibrateIMU` |
| `/offset` | `handleOffset` | `leg,joint,val` | `setLogicalOffset` |
| `/toggle` | `handleToggle` | `ab,pid` (0/1) | `setToggles` |
| `/state` | `handleState` | — | Returns JSON telemetry |

### `/gait` command vocabulary
`handleGait` translates `cmd` strings into full RC vectors: `stop` (all zero), `forward`
(t=1), `backward` (t=−1), `strafe_left` (s=1), `strafe_right` (s=−1), `rotate_left` (y=−1),
`rotate_right` (y=1). Handy for button-based control vs. an analog joystick.

### Argument parsing pattern
Every handler uses `server.hasArg("k")` then `server.arg("k").toFloat()/toInt()`, with sane
defaults when an arg is missing. `/gait_type` validates range (0–3) and returns HTTP 400 on
bad input; `/pid` and `/deadband` also 400 on missing args. Most others silently default.

### `/state` JSON shape
Hand-built JSON string (no library) for the UI to sync its 3D model:
```json
{
  "ik":[tx,ty,tz],
  "ab":true|false,
  "pid_en":true|false,
  "pid":[kp,ki,kd],
  "db":deadband,
  "offsets":[[c,f,t],[c,f,t],[c,f,t],[c,f,t]]   // per leg 0-3
}
```
This calls the NVS-backed getters on RobotController; fine at the UI's poll rate.

---

## 4. The Web UI (`WebInterface.h`)

`index_html` is a PROGMEM string holding the entire single-page app (HTML/CSS/JS), served
verbatim by `handleRoot`. The JS drives the endpoints above and polls `/state`. When changing
the API, update both the handler here and the client JS in `WebInterface.h`.

---

## 5. Security notes (important)

- **No authentication** anywhere: any device on the LAN can hit `/rc`, `/ik`, etc. and drive
  the robot, or push firmware via OTA. Acceptable on a trusted home network only.
- **OTA password is disabled** (commented). Enable `ArduinoOTA.setPassword(...)` before using
  this outside a private network.
- **Wi-Fi credentials are plaintext** in `Config.h` and committed to source. Consider moving
  them to a gitignored header or build flag.
- **All control is `HTTP_GET`**, so commands can be triggered by a simple URL (and are
  cache/log-visible). Fine for a LAN toy; not suitable for exposure to the internet.

## 6. Common tasks

- **Add an endpoint:** add a `server.on(...)` in `setupRoutes`, write a `handleX` that parses
  args and calls a `robot.*` method, and wire the client JS in `WebInterface.h`.
- **Never put robot logic here** — WebManager only translates HTTP ↔ RobotController calls.
- **Debugging control:** hit endpoints directly in a browser, e.g.
  `http://<ip>/rc?t=1&y=0&p=0&r=0&s=0`, and watch the serial gait debug output.
