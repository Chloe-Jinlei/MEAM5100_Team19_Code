// WP18-VIVE-CUBE (2026-12-07): WP18-VIVE2 + the teammate's cube auto-grab drive side
//   (Cube_AutoGrab_Release, cube_remote.h). Merged hunks are marked [CUBE].
// WP18-VIVE2 (2026-12-07): copy of WP18-VIVE with the measured sensor mounting (185 mm apart, right
//   sensor 10 mm ahead, car position = midpoint) and "go to one coordinate" (web box + Serial "g X Y").
//   Changes from WP18-VIVE are marked [VIVE2].
// WP18-VIVE (2026-12-06): copy of WP17-RECOVER-S3B (S3_Bypass) + "drive to 3 Vive points" (autonomous).
//   The S3 reads both Vive sensors and sends the raw readings in VV frames (s3link_drive.h);
//   vive_nav.h turns them into position + heading and wheel targets. Calibration is kept in NVS.
//   Wall patrol, manual drive, S3 stamina rule and telemetry are unchanged. Changes marked [VIVE].
// ESP32-WROOM manual drive + three calibrated local VL53L0X sensors.
// Motor inputs: M1=4/5, M2=25/26. Encoders: M1=32/33, M2=18/19.
// ToF: SDA21 SCL22; FRONT XSHUT13, RIGHT_FRONT14, RIGHT_MID27.
// FRONT faces forward at the frontmost right corner; longitudinal setback = 0 mm.
// S3/TopHat UART, SP/en permission and connection interlocks are removed.
// Hold-to-drive, browser heartbeat and encoder no-motion stop are retained.
// Right-hand autonomous wall patrol uses ToF + wheel odometry, without Vive or S3 gating.
// Select ESP32 Dev Module, Arduino-ESP32 3.x.
#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>
#include <esp_random.h>
#include <esp_wifi.h>
#include "tof_array.h"
#include "wall_patrol.h"
#include "telemetry_udp.h"      // [TLM] read-only UDP telemetry
// [S3LINK] UART link to the S3 Top Hat board: drive GPIO16 (RX2) <- S3 GPIO42, drive GPIO17 (TX2) -> S3 GPIO39, GND.
// Bench testing without the S3: uncomment the next line (motion is then never blocked). MUST be off for checkoff / game.
// #define S3LINK_ENFORCE 0
// !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
// [VIVE2] TOP HAT / S3 MOTION RULE TEMPORARILY DISABLED (2026-12-07, at the team's request, for Vive work).
//   0 = the wheels ignore the S3's SP / en (frames still flow, the S3 still gets the packet count).
//   1 = rule enforced: SP 0 / en 0 / S3 silent 300 ms -> motors stop.
//   >>> SET THIS BACK TO 1 BEFORE CHECKOFF / GRADED EVALUATION / MATCHES. <<<
#define S3LINK_ENFORCE 1
// !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
#include "s3link_drive.h"        // [S3LINK]
#include "s3web_drive.h"         // [S3WEB] S3 pages on this Wi-Fi: http://192.168.1.117/s3
// [CUBE] Front ToF obstacle guard during the S3 vision cube approach (front < 45 mm / no valid reading -> stop).
// 0 = PURE VISION test (2026-12-07): the S3 decides when to stop by camera only. Wheel-stall stop stays on.
#define CUBE_FRONT_TOF_GUARD 0
#include "vive_nav.h"            // [VIVE] go-to-Vive-points controller (plain C++)
#include <Preferences.h>         // [VIVE] calibration survives reboots
// [S3LINK] What counts as one "WiFi packet" reported to the Top Hat (1 packet = 1 SP):
//   1 = HTTP requests received by the web server (teammate's default, matches the S3 side)
//   0 = every 802.11 data frame addressed to us (incl. TCP ACKs / retries, drains SP several times faster)
#ifndef S3LINK_COUNT_HTTP
#define S3LINK_COUNT_HTTP 1
#endif
// [S3BYPASS] Web-page switch: true = ignore the S3 stamina / enable rule (manual + patrol work as before).
// Always false after boot. Frames to / from the S3 keep flowing either way.
volatile bool s3Bypass = false;

#if !CONFIG_IDF_TARGET_ESP32
#error "Select ESP32 Dev Module (classic ESP32-WROOM), not ESP32-C3/S3."
#endif

constexpr char AP_NAME[] = "MEAM5100-Rover";
constexpr char AP_PASSWORD[] = "MEAM5100Lab4";
const IPAddress AP_IP(192, 168, 1, 117);
const IPAddress AP_SUBNET(255, 255, 255, 0);

constexpr uint32_t PWM_HZ = 1000;
constexpr uint8_t PWM_BITS = 10;
constexpr uint32_t PWM_MAX = (1U << PWM_BITS) - 1;
constexpr uint32_t CONTROL_MS = 50;
constexpr uint32_t REPORT_MS = 250;
constexpr uint32_t HEARTBEAT_MS = 550;
constexpr uint32_t BRAKE_MS = 250;
constexpr uint32_t NO_MOTION_MS = 750;
// WP17-RECOVER: in autonomous mode the patrol controller detects a stalled
// wheel itself after ~250 ms and runs its push/back-off recovery. The motor
// layer's own cut-out is kept as a backstop but given more time, otherwise it
// would cancel the patrol in the middle of that recovery.
constexpr uint32_t AUTONOMOUS_NO_MOTION_MS = 1500;

// Encoder counts per second. (65 mm wheel, 740 counts/rev: 1 count/s = 0.276 mm/s)
// WP16-ARC: manual ceiling raised 900 -> 1500 so the real top speed can be measured.
constexpr uint16_t DEFAULT_TARGET_SPEED = 600;
constexpr uint16_t MIN_TARGET_SPEED = 200;
constexpr uint16_t MAX_TARGET_SPEED = 1500;
constexpr int16_t MIN_JOYSTICK_SPEED = 100;
// Shared maximum PWM duty cycle, in percent.
constexpr uint16_t DEFAULT_DUTY_LIMIT = 85;  // was 50
constexpr uint16_t MIN_DUTY_LIMIT = 25;
constexpr uint16_t MAX_DUTY_LIMIT = 100;
constexpr float KP = 0.020f;
constexpr float KI = 0.060f;
// WP16-ARC: speed-proportional feed-forward (% duty per count/s). The old loop
// used a fixed 25% base and relied on the slow integrator for every extra count/s.
// Tune: drive straight at a fixed target, read the settled PWM, then
// KFF ~= (settled PWM - baseDuty) / target.
constexpr float KFF = 0.030f;
// Target slew limit (counts/s per second) for increasing speed only; decreasing
// speed is applied immediately. 2500 counts/s^2 is about 0.7 m/s^2.
constexpr float ACCEL_COUNTS_PER_S2 = 2500.0f;
constexpr float START_TARGET_COUNTS = 300.0f;

struct Wheel
{
    const uint8_t motorA;
    const uint8_t motorB;
    const uint8_t encoderA;
    const uint8_t encoderB;
    const float baseDuty;
    const int forwardSign;  // +1 drives A, -1 drives B.

    volatile int32_t count = 0;
    int driveSign = 0;
    int32_t previousCount = 0;
    uint32_t lastMotion = 0;
    uint32_t startedAt = 0;
    uint32_t lastStopped = 0;
    uint16_t target = 0;
    float rampTarget = 0.0f;  // slew-limited target actually tracked
    float speed = 0.0f;
    float duty = 0.0f;
    float integral = 0.0f;
};

// Vehicle forward uses M1A and M2B.
Wheel m1{4, 5, 32, 33, 25.0f, 1};
Wheel m2{25, 26, 18, 19, 24.0f, -1};

enum class Motion { Stop, Forward, Backward, Left, Right, TestM1, TestM2, Joystick, Autonomous, ViveNav, Cube };   // [CUBE] Cube

struct DriveSettings
{
    uint16_t m1 = DEFAULT_TARGET_SPEED;
    uint16_t m2 = DEFAULT_TARGET_SPEED;
    uint16_t dutyLimit = DEFAULT_DUTY_LIMIT;
};

struct DriveRequest
{
    Motion motion = Motion::Stop;
    DriveSettings settings;
    int16_t throttle = 0;  // -1000 to +1000; positive moves forward.
    int16_t steering = 0;  // -1000 to +1000; positive turns right.
    uint32_t generation = 0;
    uint32_t refreshedAt = 0;
    WallPatrol::Config patrolConfig;
    bool recoveryStart = false;
    ViveNav::Config viveConfig;     // [VIVE]
};

struct WheelTargets
{
    int16_t m1;
    int16_t m2;
};

portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE requestMux = portMUX_INITIALIZER_UNLOCKED;
DriveRequest request;

struct WheelTelemetry
{
    unsigned int target;
    float speed;
};

struct DriveTelemetry
{
    WheelTelemetry m1;
    WheelTelemetry m2;
    unsigned int dutyLimit;
};

portMUX_TYPE telemetryMux = portMUX_INITIALIZER_UNLOCKED;
DriveTelemetry telemetry{};
// Owned by motor task. Bounded breakaway assistance is never used by manual control.
bool autonomousMotorCommand = false;
uint16_t autonomousDutyCeiling = 40;
struct MotorStopEvent {
    bool seen = false;
    unsigned int wheels = 0;
    int leftTarget = 0, rightTarget = 0;
    float leftDuty = 0, rightDuty = 0;
    uint32_t leftNoMotionMs = 0, rightNoMotionMs = 0;
};
MotorStopEvent motorStopEvent; // protected by telemetryMux

portMUX_TYPE usageMux = portMUX_INITIALIZER_UNLOCKED;
uint32_t wifiRxTotal = 0, httpRequestsTotal = 0;
uint8_t accessPointMac[6] = {};

// [VIVE/CUBE] Autonomous modes run without the browser heartbeat and get 1500 ms stall tolerance.
inline bool isAutoMotion(Motion m) { return m == Motion::Autonomous || m == Motion::ViveNav || m == Motion::Cube; }

void recordHttpRequest() {
    portENTER_CRITICAL(&usageMux);
    ++httpRequestsTotal;
    portEXIT_CRITICAL(&usageMux);
}

// Counts incoming 802.11 DATA frames addressed to this AP, including retries
// and TCP ACK data frames. Nearby traffic is ignored. HTTP requests are counted
// separately: they are not a substitute for received Wi-Fi frame counts.
void onWifiPacket(void* buffer, wifi_promiscuous_pkt_type_t type) {
    if (!buffer || type != WIFI_PKT_DATA) return;
    const auto* packet = static_cast<const wifi_promiscuous_pkt_t*>(buffer);
    if (packet->rx_ctrl.sig_len < 24 || packet->rx_ctrl.rx_state != 0 ||
        memcmp(packet->payload + 4, accessPointMac, sizeof(accessPointMac)) != 0) return;
    portENTER_CRITICAL(&usageMux);
    ++wifiRxTotal;
    portEXIT_CRITICAL(&usageMux);
}

RoverTof::Array tofArray;
void tofTask(void*) { tofArray.worker(); }

WebServer server(80);
uint32_t pageSession = 0;
long lastSequence = 0;

void ARDUINO_ISR_ATTR countEdge(Wheel& wheel);
int32_t readCount(const Wheel& wheel);
void forceLow(const Wheel& wheel);
bool attachPwm(const Wheel& wheel);
void writeDuty(Wheel& wheel, float percent);
void stopWheel(Wheel& wheel);
void startWheel(Wheel& wheel, int direction, uint16_t target, float dutyLimit, uint32_t now);
bool updateWheel(Wheel& wheel, uint16_t target, float dutyLimit, uint32_t now, float elapsedSeconds);
DriveRequest readRequest();
bool setRequest(Motion motion, DriveSettings settings = {}, int16_t throttle = 0, int16_t steering = 0);
bool decodeMotion(const String& command, Motion& motion);
WheelTargets getWheelTargets(const DriveRequest& next);
// Explicit declaration prevents Arduino's prototype generator from placing a
// MotorRuntime-dependent signature before the type is declared.
struct MotorRuntime;
void motorStep(MotorRuntime& runtime, uint32_t now);

WallPatrol::Controller patrolController; // motor-task owned

// [VIVE] ---------------------------------------------------------------------------------------
ViveNav::Controller viveController;      // motor-task owned
uint32_t viveGeneration = 0;
portMUX_TYPE viveMux = portMUX_INITIALIZER_UNLOCKED;
ViveNav::Calib viveCalib;                // protected by viveMux; saved in NVS
ViveNav::HeadingCal viveHeadingCal;      // HTTP-task owned
ViveNav::Config viveLastConfig;          // last targets / settings (page defaults), protected by viveMux
struct ViveTelemetry {
    const char* state = "IDLE";
    const char* reason = "Idle";
    int index = 0, count = 0;
    float dist = 0, err = 0;
    bool flipped = false;
};
ViveTelemetry viveTelemetry;             // protected by viveMux
Preferences vivePrefs;

ViveNav::Sample viveSample() {
    const S3Link::ViveRaw r = S3Link::vive();
    ViveNav::Sample s;
    s.lx = r.lx; s.ly = r.ly; s.rx = r.rx; s.ry = r.ry;
    s.lok = r.lok; s.rok = r.rok; s.at = r.at; s.valid = r.valid;
    return s;
}
ViveNav::Calib readViveCalib() {
    portENTER_CRITICAL(&viveMux);
    const ViveNav::Calib c = viveCalib;
    portEXIT_CRITICAL(&viveMux);
    return c;
}
void saveViveCalib(const ViveNav::Calib& c) {
    portENTER_CRITICAL(&viveMux);
    viveCalib = c;
    portEXIT_CRITICAL(&viveMux);
    vivePrefs.putFloat("hoff", c.headingOffsetDeg);
    vivePrefs.putChar("tsign", (int8_t)c.turnSign);
    vivePrefs.putFloat("rfwd", c.refFwd);
    vivePrefs.putFloat("rleft", c.refLeft);
    vivePrefs.putBool("swap", c.swapLR);
}
void loadViveCalib() {
    vivePrefs.begin("vive", false);
    ViveNav::Calib c;
    c.headingOffsetDeg = vivePrefs.getFloat("hoff", ViveNav::geometryOffsetDeg(1));   // [VIVE2] default from the mounting
    c.turnSign = vivePrefs.getChar("tsign", 1) < 0 ? -1 : 1;
    if (!vivePrefs.isKey("hoff")) c.headingOffsetDeg = ViveNav::geometryOffsetDeg(c.turnSign);   // [VIVE2]
    c.refFwd = vivePrefs.getFloat("rfwd", 0);
    c.refLeft = vivePrefs.getFloat("rleft", 0);
    c.swapLR = vivePrefs.getBool("swap", false);
    portENTER_CRITICAL(&viveMux);
    viveCalib = c;
    portEXIT_CRITICAL(&viveMux);
    ViveNav::Config cfg;
    for (int i = 0; i < ViveNav::MAX_TARGETS; ++i) {
        char kx[4] = {'t', 'x', char('0' + i), 0}, ky[4] = {'t', 'y', char('0' + i), 0};
        cfg.targets[i].x = vivePrefs.getFloat(kx, 0);
        cfg.targets[i].y = vivePrefs.getFloat(ky, 0);
    }
    cfg.arriveRadius = vivePrefs.getFloat("rad", cfg.arriveRadius);
    cfg.cruise = vivePrefs.getFloat("spd", cfg.cruise);
    portENTER_CRITICAL(&viveMux);
    viveLastConfig = cfg;
    portEXIT_CRITICAL(&viveMux);
}
void saveViveTargets(const ViveNav::Config& cfg) {
    portENTER_CRITICAL(&viveMux);
    viveLastConfig = cfg;
    portEXIT_CRITICAL(&viveMux);
    for (int i = 0; i < ViveNav::MAX_TARGETS; ++i) {
        char kx[4] = {'t', 'x', char('0' + i), 0}, ky[4] = {'t', 'y', char('0' + i), 0};
        vivePrefs.putFloat(kx, cfg.targets[i].x);
        vivePrefs.putFloat(ky, cfg.targets[i].y);
    }
    vivePrefs.putFloat("rad", cfg.arriveRadius);
    vivePrefs.putFloat("spd", cfg.cruise);
}
void publishVive() {
    ViveTelemetry t;
    t.state = ViveNav::stateName(viveController.state());
    t.reason = viveController.reason();
    t.index = viveController.index();
    t.dist = viveController.dist();
    t.err = viveController.errDeg();
    t.flipped = viveController.flippedTurnSign();
    portENTER_CRITICAL(&viveMux);
    t.count = viveLastConfig.count;
    viveTelemetry = t;
    portEXIT_CRITICAL(&viveMux);
}
// [VIVE] end ------------------------------------------------------------------------------------
uint32_t patrolGeneration = 0;
struct PatrolTelemetry {
    bool active = false, avoiding = false, frontNoEcho = false;
    const char* state = "IDLE";
    const char* reason = "Patrol stopped";
    float headingDeg = 0, pathMm = 0, quarterTurnCounts = 0;
    float triggerCorrectedMm = 0, triggerGapMm = 0, frontTurnMm = 100, turnRemainingDeg = 0;
    float alignmentErrorDeg = 0, recoveryAngleDeg = 0, recoveryInitialMm = 0, recoveryBestMm = 0;
    float stopFrontMm = -1, stopRfMm = -1, stopRmMm = -1;
    uint32_t recoveryElapsedMs = 0;
    uint16_t stopRfRaw = 0, stopFrontRaw = 0, stopRmRaw = 0;
    uint16_t triggerRawMm = 0;
    uint8_t frontConfirmFrames = 0, rightTurnRetries = 0;
    uint8_t stableWallFrames = 0, clearanceRetries = 0;
    bool headingSuspended = false;
    bool obstacleRemembered = false;
    float rememberedGapMm = -1;
    const char* triggerSource = "NONE";
    uint32_t turns = 0;
};
portMUX_TYPE patrolMux = portMUX_INITIALIZER_UNLOCKED;
PatrolTelemetry patrolTelemetry;

WallPatrol::Input readPatrolInput() {
    RoverTof::Reading readings[RoverTof::COUNT];
    tofArray.snapshot(readings);
    WallPatrol::Input input;
    WallPatrol::Measurement* fields[] = {&input.front, &input.rightFront, &input.rightMid};
    for (uint8_t i = 0; i < RoverTof::COUNT; ++i) {
        fields[i]->fresh = readings[i].hasFrame && millis() - readings[i].frameAt < WallPatrol::SENSOR_FRESH_MS &&
            (readings[i].state == RoverTof::State::Ok || readings[i].state == RoverTof::State::NoRange);
        fields[i]->valid = readings[i].valid;
        fields[i]->mm = readings[i].valid ? RoverTof::correctedMillimeters(i, readings[i].rawMm) : 0;
        fields[i]->frameAt = readings[i].frameAt;
        fields[i]->rawMm = readings[i].rawMm;
        fields[i]->noEcho = RoverTof::noEchoReading(readings[i]);
    }
    // Convert encoder sign to vehicle-forward, preserving counter wrap.
    const uint32_t left = static_cast<uint32_t>(readCount(m1));
    const uint32_t right = static_cast<uint32_t>(readCount(m2));
    input.leftCount = static_cast<int32_t>(m1.forwardSign > 0 ? left : 0U - left);
    input.rightCount = static_cast<int32_t>(m2.forwardSign > 0 ? right : 0U - right);
    return input;
}

void publishPatrol() {
    PatrolTelemetry snapshot;
    snapshot.active = patrolController.active(); snapshot.avoiding = patrolController.avoiding();
    snapshot.frontNoEcho = patrolController.frontNoEcho();
    snapshot.rightTurnRetries = patrolController.rightTurnRetries();
    snapshot.stableWallFrames = patrolController.stableWallFrames();
    snapshot.clearanceRetries = patrolController.clearanceRetries();
    snapshot.headingSuspended = patrolController.headingSuspended();
    snapshot.alignmentErrorDeg = patrolController.alignmentErrorDegrees();
    snapshot.recoveryAngleDeg = patrolController.recoveryAngleDegrees(); snapshot.recoveryElapsedMs = patrolController.recoveryElapsedMs();
    snapshot.recoveryInitialMm = patrolController.recoveryInitialMm(); snapshot.recoveryBestMm = patrolController.recoveryBestMm();
    snapshot.stopFrontMm = patrolController.stopFrontMm(); snapshot.stopRfMm = patrolController.stopRightFrontMm();
    snapshot.stopRmMm = patrolController.stopRightMiddleMm(); snapshot.stopRfRaw = patrolController.stopRightFrontRaw();
    snapshot.stopFrontRaw = patrolController.stopFrontRaw(); snapshot.stopRmRaw = patrolController.stopRightMiddleRaw();
    snapshot.state = patrolController.stateName(); snapshot.reason = patrolController.reason();
    snapshot.headingDeg = patrolController.headingDegrees(); snapshot.pathMm = patrolController.pathMm();
    snapshot.quarterTurnCounts = patrolController.config().quarterTurnCounts(); snapshot.turns = patrolController.turns();
    snapshot.triggerRawMm = patrolController.triggerRawMm(); snapshot.triggerCorrectedMm = patrolController.triggerCorrectedMm();
    snapshot.triggerGapMm = patrolController.triggerGapMm(); snapshot.frontTurnMm = patrolController.config().frontTurnMm;
    snapshot.frontConfirmFrames = patrolController.frontConfirmFrames(); snapshot.turnRemainingDeg = patrolController.turnRemainingDegrees();
    snapshot.obstacleRemembered = patrolController.obstacleRemembered(); snapshot.rememberedGapMm = patrolController.rememberedGapMm();
    snapshot.triggerSource = patrolController.triggerSource();
    portENTER_CRITICAL(&patrolMux);
    patrolTelemetry = snapshot;
    portEXIT_CRITICAL(&patrolMux);
}


#include "web_local.h"  // compressed, drive-local UI

void ARDUINO_ISR_ATTR countEdge(Wheel& wheel)
{
    const bool a = digitalRead(wheel.encoderA);
    const bool b = digitalRead(wheel.encoderB);
    portENTER_CRITICAL_ISR(&encoderMux);
    wheel.count += (a == b) ? 1 : -1;
    portEXIT_CRITICAL_ISR(&encoderMux);
}

void ARDUINO_ISR_ATTR onM1Edge()
{
    countEdge(m1);
}

void ARDUINO_ISR_ATTR onM2Edge()
{
    countEdge(m2);
}

int32_t readCount(const Wheel& wheel)
{
    portENTER_CRITICAL(&encoderMux);
    const int32_t count = wheel.count;
    portEXIT_CRITICAL(&encoderMux);
    return count;
}

void forceLow(const Wheel& wheel)
{
    pinMode(wheel.motorA, OUTPUT);
    digitalWrite(wheel.motorA, LOW);
    pinMode(wheel.motorB, OUTPUT);
    digitalWrite(wheel.motorB, LOW);
}

bool attachPwm(const Wheel& wheel)
{
    return ledcAttach(wheel.motorA, PWM_HZ, PWM_BITS) &&
           ledcAttach(wheel.motorB, PWM_HZ, PWM_BITS);
}

void haltMotors(const char* message)
{
    forceLow(m1);
    forceLow(m2);
    Serial0.println(message);
    while (true)
    {
        delay(1000);
    }
}

void writePwm(uint8_t pin, uint32_t value)
{
    if (!ledcWrite(pin, value))
    {
        haltMotors("PWM error. Switch off the motor supply and reset the board.");
    }
}

void writeDuty(Wheel& wheel, float percent)
{
    if (autonomousMotorCommand && percent > 0 && wheel.target >= 130 &&
        (millis() - wheel.startedAt < 150 || millis() - wheel.lastMotion >= 180)) {
        // Break static friction briefly on normal/goal-nav moves (>=130 cps) while keeping slow visual creep gentle
        const float boost = min(38.0f, static_cast<float>(autonomousDutyCeiling));
        percent = max(percent, boost);
    }
    const uint8_t pin = wheel.driveSign > 0 ? wheel.motorA : wheel.motorB;
    const uint32_t value = static_cast<uint32_t>(percent * PWM_MAX / 100.0f + 0.5f);
    writePwm(pin, value);
    wheel.duty = percent;
}

void stopWheel(Wheel& wheel)
{
    writePwm(wheel.motorA, 0);
    writePwm(wheel.motorB, 0);
    if (wheel.driveSign != 0)
    {
        wheel.lastStopped = millis();
    }
    wheel.driveSign = 0;
    wheel.target = 0;
    wheel.rampTarget = 0.0f;
    wheel.duty = 0.0f;
    wheel.speed = 0.0f;
    wheel.integral = 0.0f;
}

void startWheel(Wheel& wheel, int direction, uint16_t target, float dutyLimit, uint32_t now)
{
    wheel.driveSign = wheel.forwardSign * direction;
    wheel.target = target;
    wheel.previousCount = readCount(wheel);
    wheel.lastMotion = now;
    wheel.startedAt = now;
    wheel.speed = 0.0f;
    wheel.integral = 0.0f;
    wheel.rampTarget = min(static_cast<float>(target), START_TARGET_COUNTS);
    writeDuty(wheel, constrain(wheel.baseDuty + KFF * wheel.rampTarget, 0.0f, dutyLimit));
}

bool updateWheel(Wheel& wheel, uint16_t target, float dutyLimit, uint32_t now, float elapsedSeconds)
{
    if (wheel.driveSign == 0)
    {
        return true;
    }

    const int32_t count = readCount(wheel);
    const int32_t delta = wheel.driveSign * (count - wheel.previousCount);
    wheel.previousCount = count;
    wheel.speed = delta / elapsedSeconds;
    if (delta > 0)
    {
        wheel.lastMotion = now;
    }
    if (now - wheel.lastMotion >= (autonomousMotorCommand ? AUTONOMOUS_NO_MOTION_MS : NO_MOTION_MS))
    {
        return false;
    }

    wheel.target = target;
    // Slew-limit acceleration only; a lower request takes effect immediately.
    wheel.rampTarget = min(static_cast<float>(target), wheel.rampTarget + ACCEL_COUNTS_PER_S2 * elapsedSeconds);
    const float error = wheel.rampTarget - wheel.speed;
    const float proportionalDuty = wheel.baseDuty + KFF * wheel.rampTarget + KP * error;
    const float nextIntegral = wheel.integral + KI * error * elapsedSeconds;
    const float nextDuty = proportionalDuty + nextIntegral;

    // Hold the integrator when the error would push beyond the output limits.
    if (!((nextDuty > dutyLimit && error > 0.0f) ||
          (nextDuty < 0.0f && error < 0.0f)))
    {
        wheel.integral = nextIntegral;
    }
    writeDuty(wheel, constrain(proportionalDuty + wheel.integral, 0.0f, dutyLimit));
    return true;
}

DriveRequest readRequest()
{
    portENTER_CRITICAL(&requestMux);
    const DriveRequest snapshot = request;
    portEXIT_CRITICAL(&requestMux);
    return snapshot;
}

bool setRequest(Motion motion, DriveSettings settings, int16_t throttle, int16_t steering)
{
    remoteCancel(); // [CUBE] any manual request, including Stop, relinquishes vision control
    portENTER_CRITICAL(&requestMux);
    request.motion = motion;
    request.settings = settings;
    request.throttle = throttle;
    request.steering = steering;
    ++request.generation;
    request.refreshedAt = millis();
    portEXIT_CRITICAL(&requestMux);
    return true;
}

bool renewRequest(DriveSettings settings, int16_t throttle, int16_t steering)
{
    portENTER_CRITICAL(&requestMux);
    const uint32_t now = millis();
    const bool active = request.motion != Motion::Stop && !isAutoMotion(request.motion) && now - request.refreshedAt < HEARTBEAT_MS;
    if (active) {
        request.settings = settings;
        request.throttle = throttle;
        request.steering = steering;
        request.refreshedAt = now;
    }
    portEXIT_CRITICAL(&requestMux);
    return active;
}

void cancelRequest(uint32_t generation)
{
    portENTER_CRITICAL(&requestMux);
    if (request.generation == generation)
    {
        request.motion = Motion::Stop;
    }
    portEXIT_CRITICAL(&requestMux);
}

void printSpeeds()
{
    Serial0.printf("M1%c speed=%.0f PWM=%.1f%% | M2%c speed=%.0f PWM=%.1f%%\n",
                   m1.driveSign > 0 ? 'A' : 'B', m1.speed, m1.duty,
                   m2.driveSign > 0 ? 'A' : 'B', m2.speed, m2.duty);
}

void publishTelemetry(unsigned int dutyLimit)
{
    const DriveTelemetry snapshot{{m1.target, m1.speed}, {m2.target, m2.speed}, dutyLimit};
    portENTER_CRITICAL(&telemetryMux);
    telemetry = snapshot;
    portEXIT_CRITICAL(&telemetryMux);
}

WheelTargets getWheelTargets(const DriveRequest& next)
{
    if (next.motion == Motion::Stop) return {0, 0};
    if (next.motion == Motion::Joystick)
    {
        const int32_t left = next.throttle + next.steering;
        const int32_t right = next.throttle - next.steering;
        const int32_t scale = max(1000L, max(abs(left), abs(right)));
        int16_t leftSpeed = left * next.settings.m1 / scale;
        int16_t rightSpeed = right * next.settings.m2 / scale;
        if (abs(leftSpeed) < MIN_JOYSTICK_SPEED) leftSpeed = 0;
        if (abs(rightSpeed) < MIN_JOYSTICK_SPEED) rightSpeed = 0;
        return {leftSpeed, rightSpeed};
    }

    int16_t left = next.settings.m1;
    int16_t right = next.settings.m2;
    if (next.motion == Motion::Backward || next.motion == Motion::Left) left = -left;
    if (next.motion == Motion::Backward || next.motion == Motion::Right) right = -right;
    if (next.motion == Motion::TestM2) left = 0;
    if (next.motion == Motion::TestM1) right = 0;
    return {left, right};
}

bool isReversing(const Wheel& wheel, int16_t target)
{
    // Multiplying by forwardSign converts the output direction to vehicle direction.
    return wheel.driveSign * wheel.forwardSign * target < 0;
}

bool followTarget(Wheel& wheel, int16_t target, float dutyLimit, uint32_t now, float elapsedSeconds)
{
    if (target == 0)
    {
        stopWheel(wheel);
        return true;
    }

    if (wheel.driveSign == 0)
    {
        if (now - wheel.lastStopped >= BRAKE_MS)
        {
            startWheel(wheel, target > 0 ? 1 : -1, abs(target), dutyLimit, now);
        }
        return true;
    }
    return updateWheel(wheel, abs(target), dutyLimit, now, elapsedSeconds);
}

struct MotorRuntime {
    bool running = false;
    uint32_t generation = 0, lastBrake = 0, lastSample = 0, lastReport = 0;
};

// One iteration is separate so host tests exercise the actual motor-output path.
void motorStep(MotorRuntime& runtime, uint32_t now)
{
    DriveRequest next = readRequest();
    CubeRemoteState cube = remoteChecked(now);   // [CUBE]
    if (cube.status == 1) {
        next.motion = Motion::Cube;
        next.settings.dutyLimit = 65;   // raised from 35% so S3 Vive goal navigation turns cleanly over wood seams
        next.refreshedAt = now;
#if CUBE_FRONT_TOF_GUARD
        // Front sensor remains an obstacle guard, never a substitute for cube range.
        const auto scene = readPatrolInput();
        if (!scene.front.fresh || (!scene.front.valid && !scene.front.noEcho) || (scene.front.valid && scene.front.mm < 45)) {
            remoteCancel(2); cube.status = 2; next.motion = Motion::Stop;
        }
#endif
    }
    if (!s3Bypass && !S3Link::motionAllowed() && next.motion != Motion::Stop) {   // [S3LINK] SP 0 / en 0 / S3 silent 300 ms ([S3BYPASS] skips this)
        if (next.motion == Motion::Cube) remoteCancel(2);   // [CUBE]
        cancelRequest(next.generation);   // cancels manual AND patrol: no automatic restart when en returns
        next.motion = Motion::Stop;
    }
    if (next.motion != Motion::Stop && !isAutoMotion(next.motion) && now - next.refreshedAt >= HEARTBEAT_MS) {
        cancelRequest(next.generation);
        next.motion = Motion::Stop;
    }
    const uint16_t dutyLimit = next.settings.dutyLimit;
    autonomousMotorCommand = isAutoMotion(next.motion);
    autonomousDutyCeiling = dutyLimit;
    WheelTargets targets = getWheelTargets(next);
    if (next.motion == Motion::Cube) targets = {cube.left, cube.right};   // [CUBE]
    if (next.motion == Motion::Autonomous) {
        const auto input = readPatrolInput();
        if (patrolGeneration != next.generation) {
            patrolGeneration = next.generation;
            if (next.recoveryStart) patrolController.startRecovery(next.patrolConfig, input, now);
            else patrolController.start(next.patrolConfig, input, now);
        }
        const auto output = patrolController.tick(input, now);
        targets = {output.left, output.right};
        if (!patrolController.active()) {
            cancelRequest(next.generation);
            next.motion = Motion::Stop;
            targets = {0, 0};
        }
    } else if (patrolController.active() ||
               (patrolController.state() != WallPatrol::State::Idle && next.generation != patrolGeneration)) {
        patrolController.stop();
        patrolGeneration = next.generation;
    }
    publishPatrol();
    // [VIVE] drive to the Vive points
    if (next.motion == Motion::ViveNav) {
        if (viveGeneration != next.generation) {
            viveGeneration = next.generation;
            viveController.start(next.viveConfig, readViveCalib(), now);
        }
        const auto out = viveController.tick(viveSample(), now);
        targets = {out.left, out.right};
        if (viveController.flippedTurnSign()) {          // learned the turn direction: keep it
            ViveNav::Calib c = readViveCalib();
            if (c.turnSign != viveController.calib().turnSign) {
                c.turnSign = viveController.calib().turnSign;
                portENTER_CRITICAL(&viveMux); viveCalib = c; portEXIT_CRITICAL(&viveMux);
                Serial0.printf("[VIVE] turn direction learned: turnSign=%d (press Save calibration to keep it)\n", c.turnSign);
            }
        }
        if (!viveController.active()) {
            cancelRequest(next.generation);
            next.motion = Motion::Stop;
            targets = {0, 0};
        }
    } else if (viveController.active()) {      // another command took over: Done / Fault stay visible
        viveController.stop();
        viveGeneration = next.generation;
    }
    publishVive();
    const bool reversing = isReversing(m1, targets.m1) || isReversing(m2, targets.m2);

    if (runtime.running && (next.motion == Motion::Stop ||
        next.generation != runtime.generation || reversing || (targets.m1 == 0 && targets.m2 == 0))) {
        stopWheel(m1);
        stopWheel(m2);
        if (runtime.running) {
            runtime.lastBrake = now;
            Serial0.println("Stopped.");
        }
        runtime.running = false;
        publishTelemetry(0);
    }

    if (!runtime.running && (targets.m1 != 0 || targets.m2 != 0) && now - runtime.lastBrake >= BRAKE_MS) {
        if (targets.m1 != 0)
            startWheel(m1, targets.m1 > 0 ? 1 : -1, abs(targets.m1), dutyLimit, now);
        if (targets.m2 != 0)
            startWheel(m2, targets.m2 > 0 ? 1 : -1, abs(targets.m2), dutyLimit, now);
        publishTelemetry(dutyLimit);
        runtime.generation = next.generation;
        runtime.lastSample = runtime.lastReport = now;
        runtime.running = true;
    }

    if (runtime.running && now - runtime.lastSample >= CONTROL_MS) {
        const float elapsedSeconds = (now - runtime.lastSample) / 1000.0f;
        runtime.lastSample = now;
        const bool leftMoving = followTarget(m1, targets.m1, dutyLimit, now, elapsedSeconds);
        const bool rightMoving = followTarget(m2, targets.m2, dutyLimit, now, elapsedSeconds);
        if (!leftMoving || !rightMoving) {
            if (next.motion == Motion::Cube) remoteCancel(2);   // [CUBE]
            const MotorStopEvent event{true, static_cast<unsigned int>((!leftMoving ? 1 : 0) | (!rightMoving ? 2 : 0)),
                targets.m1, targets.m2, m1.duty, m2.duty, now - m1.lastMotion, now - m2.lastMotion};
            portENTER_CRITICAL(&telemetryMux);
            motorStopEvent = event;
            portEXIT_CRITICAL(&telemetryMux);
            stopWheel(m1);
            stopWheel(m2);
            cancelRequest(runtime.generation);
            runtime.running = false;
            runtime.lastBrake = now;
            if (next.motion == Motion::ViveNav) viveController.fail("Wheel stalled: no encoder progress");   // [VIVE]
            if (next.motion == Motion::Autonomous) {
                patrolController.fail(!leftMoving && !rightMoving ? "Both wheels: no encoder progress; check breakaway torque / feedback" :
                    !leftMoving ? "Left M1: no encoder progress; inspect recorded speed / PWM" :
                    "Right M2: no encoder progress; inspect recorded speed / PWM");
                publishPatrol();
            }
            Serial0.println("Stopped: missing encoder motion. Release and press again.");
        }
        publishTelemetry(runtime.running && (m1.driveSign != 0 || m2.driveSign != 0) ? dutyLimit : 0);
    }
    if (runtime.running && now - runtime.lastReport >= REPORT_MS) {
        runtime.lastReport = now;
        printSpeeds();
    }
}

void motorTask(void*)
{
    MotorRuntime runtime;
    runtime.lastBrake = millis() - BRAKE_MS;
    for (;;) {
        const uint32_t tlmStart = micros();                  // [TLM]
        motorStep(runtime, millis());
        RoverTlm::noteStep(tlmStart, micros() - tlmStart);   // [TLM]
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void handleRoot()
{
    recordHttpRequest();
    setRequest(Motion::Stop);
    pageSession = esp_random() | 1U;
    lastSequence = 0;
    server.sendHeader("Set-Cookie", String("t19_session=") + pageSession + "; Path=/; SameSite=Strict");
    T19LocalWeb::send(server, T19Assets::app, sizeof(T19Assets::app));
}

bool decodeMotion(const String& command, Motion& motion)
{
    if (command == "stop") motion = Motion::Stop;
    else if (command == "forward") motion = Motion::Forward;
    else if (command == "backward") motion = Motion::Backward;
    else if (command == "left") motion = Motion::Left;
    else if (command == "right") motion = Motion::Right;
    else if (command == "test-m1") motion = Motion::TestM1;
    else if (command == "test-m2") motion = Motion::TestM2;
    else if (command == "joystick") motion = Motion::Joystick;
    else return false;
    return true;
}

bool parseSetting(const String& value, uint16_t minimum, uint16_t maximum, uint16_t& setting)
{
    if (value.length() == 0 || value.length() > 4)
    {
        return false;
    }
    for (size_t i = 0; i < value.length(); ++i)
    {
        if (value[i] < '0' || value[i] > '9')
        {
            return false;
        }
    }

    const long number = value.toInt();
    if (number < minimum || number > maximum)
    {
        return false;
    }
    setting = static_cast<uint16_t>(number);
    return true;
}

bool parseAxis(const String& value, int16_t& axis)
{
    const bool negative = value.startsWith("-");
    const String digits = negative ? value.substring(1) : value;
    uint16_t magnitude;
    if (!parseSetting(digits, 0, 1000, magnitude))
    {
        return false;
    }
    axis = negative ? -static_cast<int16_t>(magnitude) : magnitude;
    return true;
}

bool parseUint32(const String& value, uint32_t& number)
{
    if (value.length() == 0 || value.length() > 10) return false;
    number = 0;
    for (size_t i = 0; i < value.length(); ++i) {
        const char c = value[i];
        if (c < '0' || c > '9') return false;
        const uint32_t digit = static_cast<uint32_t>(c - '0');
        if (number > (UINT32_MAX - digit) / 10U) return false;
        number = number * 10U + digit;
    }
    return true;
}

void handleDrive()
{
    recordHttpRequest();
    uint32_t sequence = 0;
    if (pageSession == 0 || server.arg("session") != String(pageSession) ||
        !parseUint32(server.arg("seq"), sequence) || !sequence || sequence > 0x7FFFFFFFUL ||
        sequence <= static_cast<uint32_t>(lastSequence)) {
        server.send(409, "text/plain", "Open the current control page.");
        return;
    }
    // Reject delayed/duplicate commands within the current control-page session.
    lastSequence = static_cast<long>(sequence);
    const String command = server.arg("command");
    if (command == "stop") {
        setRequest(Motion::Stop);
        server.send(204);
        return;
    }

    DriveSettings settings;
    if (!parseSetting(server.arg("left"), MIN_TARGET_SPEED, MAX_TARGET_SPEED, settings.m1) ||
        !parseSetting(server.arg("right"), MIN_TARGET_SPEED, MAX_TARGET_SPEED, settings.m2) ||
        !parseSetting(server.arg("pwm"), MIN_DUTY_LIMIT, MAX_DUTY_LIMIT, settings.dutyLimit)) {
        server.send(400, "text/plain", "Drive setting outside the allowed range.");
        return;
    }
    int16_t throttle = 0, steering = 0;
    if ((command == "joystick" || (command == "keep" && readRequest().motion == Motion::Joystick)) &&
        (!parseAxis(server.arg("throttle"), throttle) || !parseAxis(server.arg("steering"), steering))) {
        server.send(400, "text/plain", "Joystick axis outside the allowed range.");
        return;
    }
    bool accepted;
    if (command == "keep") accepted = renewRequest(settings, throttle, steering);
    else {
        Motion motion;
        if (!decodeMotion(command, motion)) {
            server.send(400, "text/plain", "Unknown command.");
            return;
        }
        accepted = setRequest(motion, settings, throttle, steering);
    }
    server.send(accepted ? 204 : 409, "text/plain", accepted ? "" : "Stopped. Release and press again.");
}

bool parsePatrolFloat(const String& text, float minimum, float maximum, float& value) {
    if (text.length() == 0 || text.length() > 12) return false;
    bool dot = false, digit = false;
    for (size_t i = 0; i < text.length(); ++i) {
        const char c = text[i];
        if (c == '.' && !dot) { dot = true; continue; }
        if (c < '0' || c > '9') return false;
        digit = true;
    }
    if (!digit) return false;
    char* end = nullptr;
    value = strtof(text.c_str(), &end);
    return end && *end == '\0' && isfinite(value) && value >= minimum && value <= maximum;
}

WallPatrol::Config webPatrolConfig;      // [HPATROL] last patrol settings accepted from the page
bool haveWebPatrolConfig = false;

void handlePatrol() {
    recordHttpRequest();
    uint32_t sequence = 0;
    if (pageSession == 0 || server.arg("session") != String(pageSession) ||
        !parseUint32(server.arg("seq"), sequence) || !sequence || sequence > 0x7FFFFFFFUL ||
        sequence <= static_cast<uint32_t>(lastSequence)) {
        server.send(409, "text/plain", "Open the current control page."); return;
    }
    lastSequence = static_cast<long>(sequence);
    const String action = server.arg("action");
    if (action == "stop") { setRequest(Motion::Stop); server.send(204); return; }
    if (action != "start" && action != "recover") { server.send(400, "text/plain", "Unknown patrol action."); return; }
    WallPatrol::Config config;
    if (!parsePatrolFloat(server.arg("diameter"), 20, 200, config.wheelDiameterMm) ||
        !parsePatrolFloat(server.arg("track"), 80, 500, config.trackMm) ||
        !parsePatrolFloat(server.arg("counts"), 10, 100000, config.countsPerRev) ||
        !parsePatrolFloat(server.arg("tail"), 0, 400, config.midToTailMm) ||
        !parsePatrolFloat(server.arg("wall"), 50, 200, config.wallMm) ||
        !parsePatrolFloat(server.arg("front"), 70, 180, config.frontTurnMm) ||
        !parsePatrolFloat(server.arg("speed"), 30, 400, config.cruiseMmPerSec) ||
        !parseSetting(server.arg("duty"), 25, 100, config.dutyLimit)) {
        server.send(400, "text/plain", "Invalid patrol settings."); return;
    }
    // Older cached pages omit this new field; retain the 40mm default.
    if (server.arg("margin").length() && !parsePatrolFloat(server.arg("margin"), 20, 100, config.cornerMarginMm)) {
        server.send(400, "text/plain", "Invalid rear corner margin."); return;
    }
    // Validate without mutating the motor-owned controller from the HTTP task.
    WallPatrol::Controller probe;
    const auto probeInput = readPatrolInput();
    const bool accepted = action == "recover" ? probe.startRecovery(config, probeInput, millis()) :
        probe.start(config, probeInput, millis());
    if (!accepted) {
        server.send(409, "text/plain", probe.reason()); return;
    }
    remoteCancel(); // [CUBE] patrol is an explicit manual takeover
    portENTER_CRITICAL(&requestMux);
    request.motion = Motion::Autonomous;
    request.patrolConfig = config;
    request.recoveryStart = action == "recover";
    request.settings.dutyLimit = config.dutyLimit;
    ++request.generation;
    request.refreshedAt = millis();
    portEXIT_CRITICAL(&requestMux);
    webPatrolConfig = config; haveWebPatrolConfig = true;   // [HPATROL] the S3 start reuses these settings
    server.send(204);
}

// [HPATROL 12-08] Wall patrol started / stopped by the S3 (WP,1 / WP,0 frames) for the high goal:
// the S3 lets WP17 carry the robot up the ramp, stops it on the bridge and takes over with an AR session.
// Settings = the last patrol started from this page since boot, else the page defaults (WallPatrol::Config).
// Start only from a stopped drive (never takes over manual driving, Vive nav or a cube session).
bool s3PatrolCommand(bool start) {
    static uint32_t lastPrint = 0;
    const Motion m = readRequest().motion;
    if (!start) {
        if (m == Motion::Autonomous) { setRequest(Motion::Stop); Serial0.println("[HPATROL] wall patrol stopped by the S3"); }
        return true;
    }
    if (m == Motion::Autonomous) return true;                       // already running (WP,1 is repeated)
    const bool quiet = millis() - lastPrint < 1000;
    if (m != Motion::Stop || remoteRead().status == 1) {
        if (!quiet) { lastPrint = millis(); Serial0.println("[HPATROL] start refused: the drive is busy (manual / Vive / cube)"); }
        return false;
    }
    if (!s3Bypass && !S3Link::motionAllowed()) {
        if (!quiet) { lastPrint = millis(); Serial0.println("[HPATROL] start refused: S3 en = 0 (SP / Top Hat)"); }
        return false;
    }
    WallPatrol::Config config = haveWebPatrolConfig ? webPatrolConfig : WallPatrol::Config();

    config.cruiseMmPerSec = 320.0f; // Same mm/s units as the wall patrol page
    WallPatrol::Controller probe;
    if (!probe.start(config, readPatrolInput(), millis())) {
        if (!quiet) { lastPrint = millis(); Serial0.printf("[HPATROL] start refused: %s\n", probe.reason()); }
        return false;
    }
    remoteCancel();
    portENTER_CRITICAL(&requestMux);
    request.motion = Motion::Autonomous;
    request.patrolConfig = config;
    request.recoveryStart = false;
    request.settings.dutyLimit = config.dutyLimit;
    ++request.generation;
    request.refreshedAt = millis();
    portEXIT_CRITICAL(&requestMux);
    Serial0.printf("[HPATROL] wall patrol started by the S3 (%s settings)\n", haveWebPatrolConfig ? "web page" : "default");
    return true;
}

float readAppliedDuty(const Wheel& wheel)
{
    // A wheel is driven through one of its two PWM pins at a time.
    const uint32_t dutyA = ledcRead(wheel.motorA);
    const uint32_t dutyB = ledcRead(wheel.motorB);
    return 100.0f * max(dutyA, dutyB) / (PWM_MAX + 1U);
}

// [VIVE] signed decimal ("-12.5")
bool parseSignedFloat(const String& text, float minimum, float maximum, float& value) {
    if (text.length() && text[0] == '-') {
        float v;
        if (!parsePatrolFloat(text.substring(1), 0, -minimum, v)) return false;
        value = -v; return value >= minimum && value <= maximum;
    }
    return parsePatrolFloat(text, 0, maximum, value) && value >= minimum;
}

// [VIVE] {"frames":..,"age":..,"lok":..,"rok":..,"lx":..,...,"ok":..,"x":..,"y":..,"hdg":..,"sep":..,"nav":{...},"cal":{...}}
int viveJson(char* out, size_t cap) {
    const S3Link::ViveRaw r = S3Link::vive();
    const ViveNav::Calib c = readViveCalib();
    const uint32_t now = millis();
    const ViveNav::Pose p = ViveNav::poseFrom(viveSample(), c, now, 350);
    portENTER_CRITICAL(&viveMux);
    const ViveTelemetry t = viveTelemetry;
    const ViveNav::Config cfg = viveLastConfig;
    portEXIT_CRITICAL(&viveMux);
    return snprintf(out, cap,
        "{\"frames\":%lu,\"age\":%ld,\"lok\":%s,\"rok\":%s,\"lx\":%u,\"ly\":%u,\"rx\":%u,\"ry\":%u,"
        "\"ok\":%s,\"x\":%.1f,\"y\":%.1f,\"hdg\":%.1f,\"sep\":%.1f,\"upmm\":%.3f,"
        "\"nav\":{\"state\":\"%s\",\"reason\":\"%s\",\"index\":%d,\"count\":%d,\"dist\":%.1f,\"err\":%.1f,\"flipped\":%s},"
        "\"cal\":{\"hoff\":%.1f,\"tsign\":%d,\"rfwd\":%.1f,\"rleft\":%.1f,\"swap\":%s,\"calStarted\":%s},"
        "\"cfg\":{\"t\":[%.0f,%.0f,%.0f,%.0f,%.0f,%.0f],\"rad\":%.0f,\"spd\":%.0f}}",
        (unsigned long)r.frames, r.valid ? (long)(now - r.at) : -1L, r.lok ? "true" : "false", r.rok ? "true" : "false",
        r.lx, r.ly, r.rx, r.ry, p.ok ? "true" : "false", p.x, p.y, p.hdg, p.sep, p.sep / VIVE_SENSOR_SPACING_MM,
        t.state, t.reason, t.index, t.count, t.dist, t.err, t.flipped ? "true" : "false",
        c.headingOffsetDeg, c.turnSign, c.refFwd, c.refLeft, c.swapLR ? "true" : "false",
        viveHeadingCal.started ? "true" : "false",
        cfg.targets[0].x, cfg.targets[0].y, cfg.targets[1].x, cfg.targets[1].y, cfg.targets[2].x, cfg.targets[2].y,
        cfg.arriveRadius, cfg.cruise);
}

// [VIVE2] Start a Vive run (web page and Serial). saveTargets = remember them as the page's 3 points.
bool startViveNav(ViveNav::Config cfg, uint16_t duty, bool saveTargets, const char*& why) {
    if (cfg.slowRadius < cfg.arriveRadius * 2) cfg.slowRadius = cfg.arriveRadius * 2;
    if (!s3Bypass && !S3Link::motionAllowed()) { why = "S3 says STOP (SP 0 / en 0 / no link)."; return false; }
    if (saveTargets) saveViveTargets(cfg);
    remoteCancel();   // [CUBE] a Vive run takes over from the vision approach
    portENTER_CRITICAL(&requestMux);
    request.motion = Motion::ViveNav;
    request.viveConfig = cfg;
    request.settings.dutyLimit = duty;
    ++request.generation;
    request.refreshedAt = millis();
    portEXIT_CRITICAL(&requestMux);
    Serial0.printf("[VIVE] start: %d point(s), first (%.0f, %.0f), radius %.0f, speed %.0f\n", cfg.count,
                   cfg.targets[0].x, cfg.targets[0].y, cfg.arriveRadius, cfg.cruise);
    return true;
}

// [VIVE] POST /vive  action = start | stop | cal1 | cal2 | here | savecal
//   start: t0x t0y t1x t1y t2x t2y (Vive units), n (1..3 points), rad, spd, duty
//   here : i = 0..2 -> reply has the current position, the page puts it in that target's boxes
//   savecal: hoff tsign rfwd rleft swap
void handleVive() {
    recordHttpRequest();
    uint32_t sequence = 0;
    if (pageSession == 0 || server.arg("session") != String(pageSession) ||
        !parseUint32(server.arg("seq"), sequence) || !sequence || sequence > 0x7FFFFFFFUL ||
        sequence <= static_cast<uint32_t>(lastSequence)) {
        server.send(409, "text/plain", "Open the current control page."); return;
    }
    lastSequence = static_cast<long>(sequence);
    const String action = server.arg("action");
    char msg[160] = "";
    if (action == "stop") { setRequest(Motion::Stop); server.send(204); return; }
    if (action == "start") {
        ViveNav::Config cfg;
        uint32_t n = 3;
        if (!parseUint32(server.arg("n"), n) || n < 1 || n > 3) { server.send(400, "text/plain", "n must be 1..3"); return; }
        cfg.count = (int)n;
        for (int i = 0; i < 3; ++i) {
            const String kx = String("t") + i + "x", ky = String("t") + i + "y";
            if (!parsePatrolFloat(server.arg(kx), 0, 20000, cfg.targets[i].x) || !parsePatrolFloat(server.arg(ky), 0, 20000, cfg.targets[i].y)) {
                if (i < cfg.count) { server.send(400, "text/plain", "Target coordinates missing or invalid."); return; }
                cfg.targets[i] = {};
            }
        }
        uint16_t duty = 60;
        if (!parsePatrolFloat(server.arg("rad"), 10, 1000, cfg.arriveRadius) ||
            !parsePatrolFloat(server.arg("spd"), 250, 1400, cfg.cruise) ||
            !parseSetting(server.arg("duty"), 25, 100, duty)) {
            server.send(400, "text/plain", "Invalid radius / speed / PWM."); return;
        }
        const char* why = "";
        if (!startViveNav(cfg, duty, true, why)) { server.send(409, "text/plain", why); return; }
        server.send(204); return;
    }
    if (action == "goto") {                       // [VIVE2] one coordinate: gx gy (+ rad spd duty)
        ViveNav::Config cfg;
        cfg.count = 1;
        uint16_t duty = 60;
        if (!parsePatrolFloat(server.arg("gx"), 0, 20000, cfg.targets[0].x) || !parsePatrolFloat(server.arg("gy"), 0, 20000, cfg.targets[0].y)) {
            server.send(400, "text/plain", "Enter X and Y."); return;
        }
        if (!parsePatrolFloat(server.arg("rad"), 10, 1000, cfg.arriveRadius) ||
            !parsePatrolFloat(server.arg("spd"), 250, 1400, cfg.cruise) ||
            !parseSetting(server.arg("duty"), 25, 100, duty)) {
            server.send(400, "text/plain", "Invalid radius / speed / PWM."); return;
        }
        const char* why = "";
        if (!startViveNav(cfg, duty, false, why)) { server.send(409, "text/plain", why); return; }
        server.send(204); return;
    }
    // Heading calibration uses the raw heading (offset 0) and the sensor midpoint.
    ViveNav::Calib raw = readViveCalib();
    raw.headingOffsetDeg = 0; raw.refFwd = raw.refLeft = 0;
    const ViveNav::Pose rawPose = ViveNav::poseFrom(viveSample(), raw, millis(), 350);
    if (action == "cal1") {
        if (!viveHeadingCal.begin(rawPose)) { server.send(409, "text/plain", "Both Vive sensors needed."); return; }
        snprintf(msg, sizeof(msg), "Start recorded at (%.0f, %.0f). Drive STRAIGHT forward 30-60 cm, then press step 2.", rawPose.x, rawPose.y);
    } else if (action == "cal2") {
        float off = 0, moved = 0;
        if (!viveHeadingCal.finish(rawPose, 150, off, moved)) {
            server.send(409, "text/plain", viveHeadingCal.started ? "Move further forward (at least 150 Vive units), or both sensors not seen." :
                "Press step 1 first."); return;
        }
        ViveNav::Calib c = readViveCalib();
        c.headingOffsetDeg = off;
        // [VIVE2] the mounting (185 mm / 10 mm) tells whether the Vive frame is mirrored -> turn direction
        const int ts = ViveNav::inferTurnSign(off);
        if (ts) c.turnSign = ts;
        saveViveCalib(c);
        snprintf(msg, sizeof(msg), "Heading offset = %.1f deg (moved %.0f units). %s Saved.", off, moved,
                 ts > 0 ? "Normal Vive frame, turn sign +1." : ts < 0 ? "Mirrored Vive frame, turn sign -1." :
                 "Offset fits neither frame: are the left/right sensors swapped? Turn sign kept.");
    } else if (action == "savecal") {
        ViveNav::Calib c = readViveCalib();
        float tsign = 1;
        if (!parseSignedFloat(server.arg("hoff"), -180, 180, c.headingOffsetDeg) ||
            !parseSignedFloat(server.arg("tsign"), -1, 1, tsign) ||
            !parseSignedFloat(server.arg("rfwd"), -1000, 1000, c.refFwd) ||
            !parseSignedFloat(server.arg("rleft"), -1000, 1000, c.refLeft)) {
            server.send(400, "text/plain", "Invalid calibration values."); return;
        }
        c.turnSign = tsign < 0 ? -1 : 1;
        c.swapLR = server.arg("swap") == "1";
        saveViveCalib(c);
        snprintf(msg, sizeof(msg), "Calibration saved.");
    } else if (action == "here") {
        const ViveNav::Pose p = ViveNav::poseFrom(viveSample(), readViveCalib(), millis(), 350);
        if (!p.ok) { server.send(409, "text/plain", "Both Vive sensors needed."); return; }
        snprintf(msg, sizeof(msg), "{\"x\":%.0f,\"y\":%.0f}", p.x, p.y);
        server.sendHeader("Cache-Control", "no-store");
        server.send(200, "application/json", msg); return;
    } else { server.send(400, "text/plain", "Unknown Vive action."); return; }
    Serial0.printf("[VIVE] %s\n", msg);
    server.send(200, "text/plain", msg);
}

// [S3BYPASS] {"bypass":..,"alive":..,"sp":..,"en":..,"allowed":..}
int s3Json(char* out, size_t cap) {
    const S3Link::Status st = S3Link::status();
    const bool bypass = s3Bypass;
    return snprintf(out, cap, "{\"bypass\":%s,\"alive\":%s,\"sp\":%u,\"en\":%s,\"allowed\":%s}",
        bypass ? "true" : "false", st.alive ? "true" : "false", st.sp, st.en ? "true" : "false",
        (bypass || S3Link::motionAllowed()) ? "true" : "false");
}
void handleS3Bypass() {
    recordHttpRequest();
    const String on = server.arg("on");
    if (on != "0" && on != "1") { server.send(400, "text/plain", "on must be 0 or 1"); return; }
    remoteCancel();   // [CUBE]
    s3Bypass = on == "1";
    Serial0.println(s3Bypass ? ">>> S3 stamina rule IGNORED (web switch)" : ">>> S3 stamina rule ENFORCED again (web switch)");
    char json[128];
    s3Json(json, sizeof(json));
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", json);
}

void handleTelemetry()
{
    recordHttpRequest();
    portENTER_CRITICAL(&telemetryMux);
    const DriveTelemetry snapshot = telemetry;
    const MotorStopEvent stopEvent = motorStopEvent;
    portEXIT_CRITICAL(&telemetryMux);
    const long long leftCount = static_cast<long long>(readCount(m1)) * m1.forwardSign;
    const long long rightCount = static_cast<long long>(readCount(m2)) * m2.forwardSign;
    portENTER_CRITICAL(&usageMux);
    const uint32_t wifi = wifiRxTotal, http = httpRequestsTotal;
    portEXIT_CRITICAL(&usageMux);
    // HTTP handlers run serially in loop(). Keep large reply buffers off
    // the loop task stack; the ToF/motor tasks never access these buffers.
    static char tofJson[1536];
    if (!tofArray.json(tofJson, sizeof(tofJson))) {
        Serial0.println("ToF telemetry buffer too small."); server.send(500, "text/plain", "ToF telemetry buffer too small.");
        return;
    }
    portENTER_CRITICAL(&patrolMux);
    const PatrolTelemetry patrol = patrolTelemetry;
    portEXIT_CRITICAL(&patrolMux);
    static char patrolJson[1536];
    const int patrolLength = snprintf(patrolJson, sizeof(patrolJson),
        "{\"active\":%s,\"avoiding\":%s,\"state\":\"%s\",\"reason\":\"%s\","
        "\"headingDeg\":%.1f,\"pathMm\":%.1f,\"turns\":%lu,\"quarterTurnCounts\":%.1f,"
        "\"triggerRawMm\":%u,\"triggerCorrectedMm\":%.1f,\"triggerGapMm\":%.1f,\"frontTurnMm\":%.1f,"
        "\"frontConfirmFrames\":%u,\"turnRemainingDeg\":%.1f,\"triggerSource\":\"%s\","
        "\"alignmentErrorDeg\":%.1f,\"recoveryAngleDeg\":%.1f,\"recoveryElapsedMs\":%lu,\"recoveryInitialMm\":%.1f,\"recoveryBestMm\":%.1f,"
        "\"stopFrontMm\":%.1f,\"stopRfMm\":%.1f,\"stopRmMm\":%.1f,\"stopRfRaw\":%u,\"stopFrontRaw\":%u,\"stopRmRaw\":%u,\"rightTurnRetries\":%u,\"frontNoEcho\":%s,\"obstacleRemembered\":%s,\"rememberedGapMm\":%.1f,\"motorStopSeen\":%s,\"motorStopWheels\":%u,"
        "\"stopLeftTarget\":%d,\"stopRightTarget\":%d,\"stopLeftDuty\":%.1f,\"stopRightDuty\":%.1f,"
        "\"stableWallFrames\":%u,\"clearanceRetries\":%u,\"headingSuspended\":%s}",
        patrol.active ? "true" : "false", patrol.avoiding ? "true" : "false", patrol.state, patrol.reason,
        patrol.headingDeg, patrol.pathMm, static_cast<unsigned long>(patrol.turns), patrol.quarterTurnCounts,
        patrol.triggerRawMm, patrol.triggerCorrectedMm, patrol.triggerGapMm, patrol.frontTurnMm,
        patrol.frontConfirmFrames, patrol.turnRemainingDeg, patrol.triggerSource,
        patrol.alignmentErrorDeg, patrol.recoveryAngleDeg, static_cast<unsigned long>(patrol.recoveryElapsedMs),
        patrol.recoveryInitialMm, patrol.recoveryBestMm, patrol.stopFrontMm, patrol.stopRfMm, patrol.stopRmMm, patrol.stopRfRaw, patrol.stopFrontRaw, patrol.stopRmRaw,
        patrol.rightTurnRetries, patrol.frontNoEcho ? "true" : "false", patrol.obstacleRemembered ? "true" : "false", patrol.rememberedGapMm,
        stopEvent.seen ? "true" : "false", stopEvent.wheels, stopEvent.leftTarget, stopEvent.rightTarget,
        stopEvent.leftDuty, stopEvent.rightDuty,
        patrol.stableWallFrames, patrol.clearanceRetries, patrol.headingSuspended ? "true" : "false");
    if (patrolLength < 0 || static_cast<size_t>(patrolLength) >= sizeof(patrolJson)) {
        Serial0.println("Patrol telemetry buffer too small."); server.send(500, "text/plain", "Patrol telemetry buffer too small."); return;
    }
    char s3Buf[128];
    s3Json(s3Buf, sizeof(s3Buf));
    static char viveBuf[768];                    // [VIVE]
    const int viveLength = viveJson(viveBuf, sizeof(viveBuf));
    if (viveLength < 0 || static_cast<size_t>(viveLength) >= sizeof(viveBuf)) strcpy(viveBuf, "null");
    static char json[4864];
    const int length = snprintf(json, sizeof(json),
             "{\"build\":\"WP18-VIVE-CUBE\",\"uptimeMs\":%lu,\"pwmLimit\":%u,\"m1\":{\"target\":%u,\"speed\":%.1f,\"count\":%lld,\"duty\":%.1f},"
             "\"m2\":{\"target\":%u,\"speed\":%.1f,\"count\":%lld,\"duty\":%.1f},"
             "\"usage\":{\"wifiFrames\":%lu,\"httpRequests\":%lu},\"s3\":%s,\"tof\":%s,\"patrol\":%s,\"vive\":%s}",
             static_cast<unsigned long>(millis()), snapshot.dutyLimit, snapshot.m1.target, snapshot.m1.speed, leftCount, readAppliedDuty(m1),
             snapshot.m2.target, snapshot.m2.speed, rightCount, readAppliedDuty(m2),
             static_cast<unsigned long>(wifi), static_cast<unsigned long>(http), s3Buf, tofJson, patrolJson, viveBuf);
    server.sendHeader("Cache-Control", "no-store");
    if (length < 0 || static_cast<size_t>(length) >= sizeof(json)) {
        Serial0.println("Telemetry buffer too small."); server.send(500, "text/plain", "Telemetry buffer too small.");
        return;
    }
    server.send(200, "application/json", json);
}

// Tiny read-only endpoint: diagnose HTTP availability without the full reply.
// It never resets the page session or changes a drive request.
void handleHealth() {
    recordHttpRequest();
    char json[128];
    snprintf(json, sizeof(json), "{\"build\":\"WP18-VIVE-CUBE\",\"uptimeMs\":%lu}",
        static_cast<unsigned long>(millis()));
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", json);
}

#include "telemetry_collect.h"  // [TLM] must follow the globals above

void setup()
{
    forceLow(m1);
    forceLow(m2);
    Serial0.begin(115200);

    if (!attachPwm(m1) || !attachPwm(m2))
    {
        haltMotors("PWM setup failed.");
    }
    stopWheel(m1);
    stopWheel(m2);

    pinMode(m1.encoderA, INPUT);
    pinMode(m1.encoderB, INPUT);
    pinMode(m2.encoderA, INPUT);
    pinMode(m2.encoderB, INPUT);
    attachInterrupt(digitalPinToInterrupt(m1.encoderA), onM1Edge, CHANGE);
    attachInterrupt(digitalPinToInterrupt(m2.encoderA), onM2Edge, CHANGE);

    WiFi.mode(WIFI_AP);
    if (!WiFi.softAPConfig(AP_IP, AP_IP, AP_SUBNET) ||
        !WiFi.softAP(AP_NAME, AP_PASSWORD, 1, 0, 1))
    {
        haltMotors("Wi-Fi access point setup failed.");
    }
    wifi_promiscuous_filter_t filter{};
    filter.filter_mask = WIFI_PROMIS_FILTER_MASK_DATA;
    if (esp_wifi_get_mac(WIFI_IF_AP, accessPointMac) != ESP_OK ||
        esp_wifi_set_promiscuous_filter(&filter) != ESP_OK ||
        esp_wifi_set_promiscuous_rx_cb(onWifiPacket) != ESP_OK ||
        esp_wifi_set_promiscuous(true) != ESP_OK) {
        haltMotors("Wi-Fi receive counter setup failed.");
    }
    loadViveCalib();   // [VIVE] before the motor task reads it
    if (xTaskCreate(motorTask, "motors", 4096, nullptr, 2, nullptr) != pdPASS)
    {
        haltMotors("Motor controller setup failed.");
    }

    server.on("/", HTTP_GET, handleRoot);
    server.on("/s3", HTTP_GET, handleRoot);
    server.on("/s3/", HTTP_GET, handleRoot);
    server.on("/drive", HTTP_POST, handleDrive);
    server.on("/telemetry", HTTP_GET, handleTelemetry);
    server.on("/health", HTTP_GET, handleHealth);
    server.on("/patrol", HTTP_POST, handlePatrol);
    server.on("/s3bypass", HTTP_POST, handleS3Bypass);   // [S3BYPASS]
    server.on("/vive", HTTP_POST, handleVive);           // [VIVE]
    server.onNotFound([]() {
        recordHttpRequest();
        if (T19LocalWeb::tool(server)) return; // serve HTML without UART
        if (S3Web::isS3Path(server.uri())) { S3Web::proxy(server); return; }   // [S3WEB] forward to the S3
        server.send(404, "text/plain", "Not found");
    });
    server.begin();
    // The low-priority worker owns I2C; HTTP/motor tasks never wait for ranging.
    if (xTaskCreate(tofTask, "tof-array", 6144, nullptr, 1, nullptr) != pdPASS) {
        tofArray.taskFailed();
        Serial0.println("ToF task setup failed. Manual driving remains available.");
    }
    RoverTlm::begin();  // [TLM] low-priority sender task; robot runs the same without a PC
    S3Link::begin();    // [S3LINK] Serial2 on GPIO16 RX / GPIO17 TX, 115200 8N1
    S3Web::begin(s3WebPump);
    S3Link::patrolHook = s3PatrolCommand;   // [HPATROL 12-08] WP frames from the S3   // [S3WEB] /s3/... pages are forwarded to the S3 over this link
    Serial0.printf("S3 link: RX GPIO%d <- S3 GPIO42, TX GPIO%d -> S3 GPIO39. Motion %s until the S3 sends en=1.\n",
                   S3LINK_RX_PIN, S3LINK_TX_PIN, S3LINK_ENFORCE ? "LOCKED" : "NOT enforced (bench mode)");
    Serial0.println("ToF: SDA=21 SCL=22; FRONT XSHUT=13/0x30, RIGHT_FRONT=14/0x31, RIGHT_MID=27/0x32.");

    Serial0.printf("Connect to %s and open http://", AP_NAME);
    Serial0.println(WiFi.softAPIP());
    Serial0.println(CUBE_FRONT_TOF_GUARD ? "[CUBE] front ToF guard ON in cube mode (<45 mm stops)" : "[CUBE] front ToF guard OFF in cube mode: pure vision (wheel-stall stop still on)");
    Serial0.println("[S3WEB] S3 pages (arm / gripper / beacon / cube auto / cam) at http://192.168.1.117/s3 (forwarded over UART).");
    Serial0.println("Manual drive ready. No external movement permission required. Build WP18-VIVE; read-only health endpoint /health.");
    if (!S3LINK_ENFORCE) Serial0.println("!!! TOP HAT / S3 RULE DISABLED (S3LINK_ENFORCE 0): set it back to 1 before checkoff / matches !!!");
    Serial0.println("[VIVE] Vive navigation ready: S3 sends VV frames; panel 'Vive points' on the page.");
    Serial0.println("Wall patrol ready: right-hand, encoder turns, no Vive / lap stop. Front right-corner sensor offset=0 mm; recalibrated at 50/100/200/300 mm.");
}

// [S3LINK] WiFi packets received since boot (never reset); the S3 reports the increase to the Top Hat.
uint32_t s3PacketTotal() {
    portENTER_CRITICAL(&usageMux);
    const uint32_t total = S3LINK_COUNT_HTTP ? httpRequestsTotal : wifiRxTotal;
    portEXIT_CRITICAL(&usageMux);
    return total;
}
// [S3LINK] 0 stopped, 1 manual, 2 patrol, 3 locked by the S3, 4 fault
uint8_t s3StateCode() {
    if (remoteRead().status == 1) return 5;   // [CUBE] vision approach owns the drive
    if (!s3Bypass && !S3Link::motionAllowed()) return S3Link::LOCKED;
    if (patrolController.state() == WallPatrol::State::Fault) return S3Link::FAULT;
    const Motion m = readRequest().motion;
    return isAutoMotion(m) ? S3Link::PATROL : m == Motion::Stop ? S3Link::STOPPED : S3Link::MANUAL;
}

// [VIVE2] Serial Monitor commands (115200, Newline): "g X Y" go to one Vive coordinate, "s" stop, "p" pose.
void viveSerialCommands() {
    static char line[48];
    static size_t len = 0;
    while (Serial0.available()) {
        const char ch = (char)Serial0.read();
        if (ch == '\r') continue;
        if (ch != '\n') { if (len < sizeof(line) - 1) line[len++] = ch; continue; }
        line[len] = 0; len = 0;
        float x = 0, y = 0;
        if (line[0] == 'g' && sscanf(line + 1, "%f %f", &x, &y) == 2 && x > 0 && y > 0 && x < 20000 && y < 20000) {
            ViveNav::Config cfg;
            portENTER_CRITICAL(&viveMux);
            cfg.arriveRadius = viveLastConfig.arriveRadius;
            cfg.cruise = viveLastConfig.cruise;
            portEXIT_CRITICAL(&viveMux);
            cfg.count = 1;
            cfg.targets[0] = {x, y};
            const char* why = "";
            if (!startViveNav(cfg, 70, false, why)) Serial0.printf("[VIVE] not started: %s\n", why);
        } else if (!strcmp(line, "s")) {
            setRequest(Motion::Stop);
            Serial0.println("[VIVE] stop");
        } else if (!strcmp(line, "p")) {
            const ViveNav::Pose p = ViveNav::poseFrom(viveSample(), readViveCalib(), millis(), 350);
            portENTER_CRITICAL(&viveMux);
            const ViveTelemetry t = viveTelemetry;
            portEXIT_CRITICAL(&viveMux);
            if (p.ok) Serial0.printf("[VIVE] pos (%.0f, %.0f) hdg %.1f sep %.0f (%.2f units/mm) | %s %s\n", p.x, p.y, p.hdg, p.sep,
                                     p.sep / VIVE_SENSOR_SPACING_MM, t.state, t.reason);
            else Serial0.printf("[VIVE] no position (both sensors needed) | %s %s\n", t.state, t.reason);
        } else if (line[0]) {
            Serial0.println("[VIVE] commands: g X Y | s | p");
        }
    }
}

// [S3WEB] What loop() must keep doing while an /s3 handler waits for the S3's reply.
void s3WebPump()
{
    S3Link::update(s3PacketTotal(), s3StateCode());
    remoteReply();
}

void loop()
{
    server.handleClient();
    viveSerialCommands();   // [VIVE2]
    {   // [CUBE] "stopped" = no wheel target and no encoder movement for 300 ms; the S3 may only arm then
        static uint32_t stoppedSince = 0, lastCountSample = 0;
        static int32_t prevLeft = 0, prevRight = 0;
        const uint32_t now = millis();
        if (now - lastCountSample >= 50) {
            const int32_t left = readCount(m1), right = readCount(m2);
            portENTER_CRITICAL(&telemetryMux);
            const bool targetsZero = telemetry.m1.target == 0 && telemetry.m2.target == 0;
            portEXIT_CRITICAL(&telemetryMux);
            if (!targetsZero || left != prevLeft || right != prevRight) stoppedSince = now;
            remoteStopped = targetsZero && now - stoppedSince >= 300;
            prevLeft = left; prevRight = right; lastCountSample = now;
            const auto sc = readPatrolInput();
            auto tofCode = [](const WallPatrol::Measurement& m) -> uint16_t {
                return !m.fresh ? 0 : (m.valid ? (uint16_t)constrain((int)lroundf(m.mm), 1, 9998) : (m.noEcho ? 9999 : 0));
            };
            remoteFrontMm = tofCode(sc.front);
            remoteRfMm = tofCode(sc.rightFront);   // [AVOID 12-08]
            remoteRmMm = tofCode(sc.rightMid);
        }
        remoteMayArm = readRequest().motion == Motion::Stop && remoteRead().status != 1;
    }
    S3Link::update(s3PacketTotal(), s3StateCode());   // [S3LINK] never blocks
    remoteReply();   // [CUBE] AK frame every 50 ms
    delay(1);
}
