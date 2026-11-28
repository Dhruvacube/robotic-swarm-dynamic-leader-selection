/*
 * main.cpp — Aerospace/Ground Robotic Swarm Dynamic Leader Selection Firmware
 *
 * Integrates:
 *   - SensorManager:  MPU6050 AHRS, HC-SR04, IR, NMEA GPS + encoder dead-reckoning,
 *                     piecewise LiPo SoC, online sensor noise estimation
 *   - LeaderElection: 4-factor MCDM + spatial/RSSI centroid + analytical hysteresis
 *                     + distributed majority-vote consensus + Byzantine trust filter
 *   - SwarmComm:      Dual-transport (ESP-NOW broadcast + nRF24L01+) with CRC-8 &
 *                     16-slot lock-free RX ring buffer
 *   - MotorControl:   PCA9685 PWM differential drive + PD formation heading tracker
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>

#include "SwarmConfig.h"
#include "MotorControl.h"
#include "LeaderElection.h"
#include "SensorManager.h"
#include "SwarmComm.h"

// =============================================================================
// Global Hardware & Algorithm Instances
// =============================================================================

MotorControl            motors(MOTOR1_PIN1, MOTOR1_PIN2, MOTOR2_PIN1, MOTOR2_PIN2);
SensorManager           sensors;
LeaderElection          election;
SwarmComm               radio(RF24_CE_PIN, RF24_CSN_PIN);
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PWM_I2C_ADDR);
MasterCommand           currentMasterCmd;

// Quadrature encoder counters updated in IRAM ISRs
volatile int enc1Ticks = 0;
volatile int enc2Ticks = 0;

// Non-blocking Master obstacle-avoidance state machine
enum MasterNavState : uint8_t {
    NAV_CRUISE_WAYPOINT = 0,
    NAV_AVOID_BACK      = 1,
    NAV_AVOID_TURN      = 2
};

MasterNavState masterState   = NAV_CRUISE_WAYPOINT;
unsigned long  navStateStart = 0;

// Autonomous square/patrol mission waypoints (metres in local ENU frame)
struct Waypoint2D { float x; float y; };
static const Waypoint2D MISSION_WAYPOINTS[] = {
    { 4.0f,  0.0f},
    { 4.0f,  4.0f},
    { 0.0f,  4.0f},
    { 0.0f,  0.0f}
};
static constexpr uint8_t NUM_WAYPOINTS = sizeof(MISSION_WAYPOINTS) / sizeof(MISSION_WAYPOINTS[0]);
uint8_t currentWpIdx = 0;

// Loop timers
unsigned long lastSensorMs   = 0;
unsigned long lastControlMs  = 0;
unsigned long lastElectionMs = 0;
unsigned long lastStatusMs   = 0;
unsigned long lastLedMs      = 0;
bool          ledState       = false;

// Forward declarations
void updateMasterNavigation(unsigned long nowMs);
void updateSlaveFormation(uint8_t leaderId);
void printTelemetry(unsigned long nowMs);

// =============================================================================
// Quadrature Encoder ISRs
// =============================================================================

void IRAM_ATTR encoderISR1() {
    if (digitalRead(ENCODER1_PIN_A) == digitalRead(ENCODER1_PIN_B)) {
        enc1Ticks++;
    } else {
        enc1Ticks--;
    }
}

void IRAM_ATTR encoderISR2() {
    if (digitalRead(ENCODER2_PIN_A) == digitalRead(ENCODER2_PIN_B)) {
        enc2Ticks++;
    } else {
        enc2Ticks--;
    }
}

// =============================================================================
// Setup
// =============================================================================

void setup() {
    Serial.begin(115200);
    delay(100);

    Serial.println(F("======================================================="));
    Serial.println(F("  Swarm Dynamic Leader Selection & Formation Firmware"));
    Serial.print(F("  Node ID: R"));
    Serial.print(MY_ROBOT_ID);
    Serial.print(F("  |  Swarm Size: "));
    Serial.println(SWARM_SIZE);
    Serial.println(F("======================================================="));

    pinMode(LED_BUILTIN_PIN, OUTPUT);
    digitalWrite(LED_BUILTIN_PIN, LOW);

    // I2C & PCA9685 12-bit PWM controller (1 kHz for DC H-bridge motor drivers)
    Wire.begin();
    pwm.begin();
    pwm.setPWMFreq(1000);
    motors.attachPWMDriver(&pwm, PWM_CH_LEFT, PWM_CH_RIGHT);

    // Sensor subsystem + UART2 GPS + Encoder ISRs
    float sensorHz = 1000.0f / (float)SENSOR_UPDATE_MS;
    sensors.begin(
        ULTRASONIC_TRIG, ULTRASONIC_ECHO,
        IR_SENSOR_PIN,
        ENCODER1_PIN_A, ENCODER1_PIN_B,
        ENCODER2_PIN_A, ENCODER2_PIN_B,
        sensorHz
    );
    sensors.beginGPS(&Serial2, GPS_RX_PIN, GPS_TX_PIN, GPS_BAUD);
    sensors.setBatteryPin(BATTERY_ADC_PIN, BATTERY_VREF, BATTERY_DIVIDER);

    attachInterrupt(digitalPinToInterrupt(ENCODER1_PIN_A), encoderISR1, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENCODER2_PIN_A), encoderISR2, CHANGE);

    // Leader election configuration
    election.begin(MY_ROBOT_ID, SWARM_SIZE);

    SensorWeightProfile wProfile;
    wProfile.weights[SENSOR_IMU]        = WEIGHT_IMU;
    wProfile.weights[SENSOR_ULTRASONIC] = WEIGHT_ULTRASONIC;
    wProfile.weights[SENSOR_IR]         = WEIGHT_IR;
    wProfile.weights[SENSOR_GPS]        = WEIGHT_GPS;
    wProfile.weights[SENSOR_ENCODER]    = WEIGHT_ENCODER;
    election.setWeights(wProfile);

    ElectionConfig eCfg;
    eCfg.alpha               = SCORE_ALPHA;
    eCfg.beta                = SCORE_BETA;
    eCfg.gamma               = SCORE_GAMMA;
    eCfg.delta               = SCORE_DELTA;
    eCfg.hysteresisThreshold = HYSTERESIS_TAU;
    eCfg.consensusQuorum     = CONSENSUS_QUORUM;
    eCfg.arenaRadiusM        = SWARM_ARENA_RADIUS_M;
    eCfg.adaptiveHysteresis  = (ADAPTIVE_HYSTERESIS != 0);
    eCfg.adaptiveWeights     = (ADAPTIVE_WEIGHTS != 0);
    eCfg.minEligibleTrust    = TRUST_MIN_ELIGIBLE;
    election.setElectionConfig(eCfg);

    // Dual-transport SwarmComm (ESP-NOW + nRF24L01+)
    if (!radio.begin(MY_ROBOT_ID, SWARM_SIZE, COMM_TRANSPORT_MODE)) {
        Serial.println(F("[WARN] No radio transport initialised — standalone mode"));
    }
    radio.setBroadcastInterval(BROADCAST_INTERVAL_MS);

#if TELEMETRY_CSV_MODE
    Serial.println(F("CSV_HEADER,ms,id,role,leader,term,score,tau,alive,batt,x,y,yaw"));
#endif
}

// =============================================================================
// Main Real-Time Loop (Zero Blocking Delays)
// =============================================================================

void loop() {
    unsigned long now = millis();

    // 1. Sensor Fusion, Odometry & Battery Update (20 Hz)
    if (now - lastSensorMs >= SENSOR_UPDATE_MS) {
        lastSensorMs = now;

        noInterrupts();
        int e1 = enc1Ticks;
        int e2 = enc2Ticks;
        interrupts();

        sensors.setEncoderTicks(e1, e2);
        sensors.update();

        float health[NUM_SENSORS];
        sensors.getHealthArray(health);
        election.updateAllSensorHealth(health);
        election.updateBattery(sensors.readBatteryPercent(BATTERY_VMIN, BATTERY_VMAX));
        election.updateOwnPose(sensors.getPosX(), sensors.getPosY());
        election.updateOwnNoiseStd(sensors.getNoiseEstimate());
    }

    // 2. Radio TX/RX & Ring-Buffer Drain
    radio.update(election.getMyData(), election.getCurrentLeader(), currentMasterCmd);

    SwarmPacket rxPkt;
    int8_t rxRssi = -60;
    while (radio.popReceived(rxPkt, rxRssi)) {
        RobotScoreData peerData = rxPkt.toScoreData();
        election.updatePeerData(rxPkt.senderId, peerData, rxRssi);
        radio.recordLeaderCommand(election.getCurrentLeader(), rxPkt);
    }

    // 3. Distributed Leader Election & Heartbeat Fault Detection (2 Hz)
    if (now - lastElectionMs >= ELECTION_INTERVAL_MS) {
        lastElectionMs = now;
        election.checkHeartbeats(now, HEARTBEAT_TIMEOUT_MS);
        election.runElection();
    }

    // 4. Non-Blocking Master Waypoint / Slave V-Formation Control (20 Hz)
    if (now - lastControlMs >= CONTROL_UPDATE_MS) {
        lastControlMs = now;
        if (election.amILeader()) {
            updateMasterNavigation(now);
        } else {
            updateSlaveFormation(election.getCurrentLeader());
        }
    }

    // 5. Role Status LED
    if (election.amILeader()) {
        if (now - lastLedMs >= LEADER_LED_BLINK_MS) {
            lastLedMs = now;
            ledState = !ledState;
            digitalWrite(LED_BUILTIN_PIN, ledState ? HIGH : LOW);
        }
    } else {
        digitalWrite(LED_BUILTIN_PIN, HIGH);
    }

    // 6. Structured Telemetry & Diagnostics
    if (now - lastStatusMs >= STATUS_PRINT_MS) {
        lastStatusMs = now;
        printTelemetry(now);
    }
}

// =============================================================================
// Non-Blocking Master Waypoint Navigation + Obstacle Avoidance
// =============================================================================

void updateMasterNavigation(unsigned long nowMs) {
    float distCm = sensors.getDistanceCm();
    float irVal  = sensors.getIRValue();
    bool obstacleNear = (distCm > 0.0f && distCm < MASTER_OBS_DIST_CM) || (irVal < 0.15f);

    switch (masterState) {
        case NAV_CRUISE_WAYPOINT: {
            if (obstacleNear) {
                masterState = NAV_AVOID_BACK;
                navStateStart = nowMs;
                motors.backward(155);
                currentMasterCmd.cmdType = CMD_AVOID_OBSTACLE;
                currentMasterCmd.targetSpeedPwm = 0;
                return;
            }

            // Compute bearing to active mission waypoint
            const Waypoint2D& wp = MISSION_WAYPOINTS[currentWpIdx];
            float dx = wp.x - sensors.getPosX();
            float dy = wp.y - sensors.getPosY();
            float distToWp = sqrtf(dx * dx + dy * dy);
            if (distToWp < 0.35f) {
                currentWpIdx = (currentWpIdx + 1) % NUM_WAYPOINTS;
            }

            float targetYaw = atan2f(dy, dx) * 57.2957795f;
            motors.trackHeading(sensors.getYaw(), targetYaw, DEFAULT_CRUISE_PWM);

            currentMasterCmd.cmdType        = CMD_FORMATION_V;
            currentMasterCmd.targetYawDeg   = targetYaw;
            currentMasterCmd.targetSpeedPwm = DEFAULT_CRUISE_PWM;
            break;
        }

        case NAV_AVOID_BACK: {
            if (nowMs - navStateStart >= 300) {
                masterState = NAV_AVOID_TURN;
                navStateStart = nowMs;
                motors.right90(170);
            }
            break;
        }

        case NAV_AVOID_TURN: {
            if (nowMs - navStateStart >= 400) {
                masterState = NAV_CRUISE_WAYPOINT;
            }
            break;
        }
    }
}

// =============================================================================
// Closed-Loop Slave V-Formation Tracking + Local Collision Safety
// =============================================================================

void updateSlaveFormation(uint8_t leaderId) {
    float distCm = sensors.getDistanceCm();
    if (distCm > 0.0f && distCm < SLAVE_OBS_DIST_CM) {
        // Local emergency obstacle stop/turn
        motors.right90(140);
        return;
    }

    const MasterCommand& cmd = radio.getLeaderCommand();
    if (cmd.cmdType == CMD_EMERGENCY_STOP || cmd.cmdType == CMD_AVOID_OBSTACLE) {
        motors.stop();
        return;
    }

    const RobotScoreData& leaderData = election.getPeerData(leaderId);
    if (leaderData.isAlive && leaderData.hasPose) {
        // Compute V-wedge formation slot relative to elected Master's pose & heading
        uint8_t slotIndex = (MY_ROBOT_ID > leaderId) ? (MY_ROBOT_ID - leaderId) : (leaderId - MY_ROBOT_ID);
        if (slotIndex == 0) slotIndex = 1;
        uint8_t rank = (slotIndex + 1) / 2;
        float side = (MY_ROBOT_ID % 2 == 0) ? 1.0f : -1.0f;

        float leaderRad = cmd.targetYawDeg * 0.0174532925f;
        float backOffset = -(float)rank * FORMATION_SPACING_M;
        float latOffset  = side * (float)rank * FORMATION_SPACING_M * 0.75f;

        float slotX = leaderData.posX + backOffset * cosf(leaderRad) - latOffset * sinf(leaderRad);
        float slotY = leaderData.posY + backOffset * sinf(leaderRad) + latOffset * cosf(leaderRad);

        float ex = slotX - sensors.getPosX();
        float ey = slotY - sensors.getPosY();
        float slotErrM = sqrtf(ex * ex + ey * ey);

        float desiredYaw = (slotErrM > 0.20f)
                           ? (atan2f(ey, ex) * 57.2957795f)
                           : cmd.targetYawDeg;
        int16_t speedPwm = (int16_t)constrain(
            (float)cmd.targetSpeedPwm + 90.0f * (slotErrM - 0.15f),
            0.0f, 230.0f
        );
        motors.trackHeading(sensors.getYaw(), desiredYaw, speedPwm);
    } else {
        // Heading-only velocity consensus fallback when relative coordinates unavailable
        motors.trackHeading(sensors.getYaw(), cmd.targetYawDeg, cmd.targetSpeedPwm);
    }
}

// =============================================================================
// Structured HIL Telemetry + Human Diagnostics
// =============================================================================

void printTelemetry(unsigned long nowMs) {
#if TELEMETRY_CSV_MODE
    Serial.print(F("CSV,"));
    Serial.print(nowMs);
    Serial.print(F(","));
    Serial.print(MY_ROBOT_ID);
    Serial.print(F(","));
    Serial.print(election.amILeader() ? F("MASTER") : F("SLAVE"));
    Serial.print(F(","));
    Serial.print(election.getCurrentLeader());
    Serial.print(F(","));
    Serial.print(election.getElectionTerm());
    Serial.print(F(","));
    Serial.print(election.getMyScore(), 4);
    Serial.print(F(","));
    Serial.print(election.getEffectiveTau(), 4);
    Serial.print(F(","));
    Serial.print(election.getAliveCount());
    Serial.print(F(","));
    Serial.print(sensors.readBatteryPercent(BATTERY_VMIN, BATTERY_VMAX), 1);
    Serial.print(F(","));
    Serial.print(sensors.getPosX(), 2);
    Serial.print(F(","));
    Serial.print(sensors.getPosY(), 2);
    Serial.print(F(","));
    Serial.println(sensors.getYaw(), 1);
#endif
    election.printScores();
    radio.printStatus();
}
