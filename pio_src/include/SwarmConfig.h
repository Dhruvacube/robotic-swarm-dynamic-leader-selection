/*
 * SwarmConfig.h
 *
 * Project-level configuration for the Aerospace/Ground Robotic Swarm
 * Dynamic Leader Selection Firmware (ESP32).
 * Centralises pin assignments, radio transport modes, kinematics,
 * multi-criteria adaptive weights, consensus parameters, and trust thresholds.
 */

#ifndef SWARM_CONFIG_H
#define SWARM_CONFIG_H

// =============================================================================
// Robot Identity & Swarm Topology — Override via build_flags (-D MY_ROBOT_ID=1)
// =============================================================================
#ifndef MY_ROBOT_ID
#define MY_ROBOT_ID       0       // Unique ID for this robot (0 .. MAX_SWARM_SIZE-1)
#endif

#ifndef SWARM_SIZE
#define SWARM_SIZE        6       // Configured active swarm size (up to 16 on ESP-NOW)
#endif

// Radio transport selection:
//   0 = nRF24L01+ only
//   1 = ESP-NOW connectionless 802.11 broadcast (supports up to 16 nodes + RSSI)
//   2 = Dual-redundant (ESP-NOW primary + nRF24L01+ fallback)
#ifndef COMM_TRANSPORT_MODE
#define COMM_TRANSPORT_MODE 2
#endif

// =============================================================================
// Pin Assignments — ESP32-DOIT-DevKit-V1
// =============================================================================

// Differential-drive H-bridge direction pins
#define MOTOR1_PIN1       25      // Left motor forward
#define MOTOR1_PIN2       26      // Left motor reverse
#define MOTOR2_PIN1       27      // Right motor forward
#define MOTOR2_PIN2       14      // Right motor reverse

// PCA9685 PWM channels for left/right motor enable speed control
#define PWM_I2C_ADDR      0x40
#define PWM_CH_LEFT       0
#define PWM_CH_RIGHT      1

// Quadrature wheel encoder pins (Note: GPIO20 does not exist on standard ESP32 WROOM,
// moved Encoder 1 Channel B to GPIO23 while keeping safe input-capable GPIOs)
#define ENCODER1_PIN_A    32      // Left wheel encoder channel A
#define ENCODER1_PIN_B    33      // Left wheel encoder channel B
#define ENCODER2_PIN_A    19      // Right wheel encoder channel A
#define ENCODER2_PIN_B    18      // Right wheel encoder channel B

// Wheel odometry physical constants
#define ENCODER_TICKS_PER_REV  360.0f
#define WHEEL_DIAMETER_M       0.065f
#define WHEEL_BASE_M           0.160f

// Ultrasonic rangefinder (HC-SR04)
#define ULTRASONIC_TRIG   13
#define ULTRASONIC_ECHO   12

// Analog IR proximity sensor
#define IR_SENSOR_PIN     34      // ADC1 pin (safe alongside Wi-Fi / ESP-NOW)

// UART2 NMEA GPS receiver (NEO-6M / NEO-M8N)
#define GPS_RX_PIN        16
#define GPS_TX_PIN        17
#define GPS_BAUD          9600

// nRF24L01+ SPI transceiver
#define RF24_CE_PIN       4
#define RF24_CSN_PIN      5

// Battery voltage monitoring (ADC1 + resistor divider)
#define BATTERY_ADC_PIN   35      // ADC1_CH7 (safe alongside Wi-Fi / ESP-NOW)
#define BATTERY_VREF      3.3f
#define BATTERY_DIVIDER   2.0f    // Divider for 1S LiPo (set 4.0f for 2S/3S)
#define BATTERY_VMIN      3.20f   // 0% SoC cutoff per cell
#define BATTERY_VMAX      4.20f   // 100% SoC full charge per cell

// Status indicator
#define LED_BUILTIN_PIN   2       // Onboard LED (GPIO2)

// =============================================================================
// Real-Time Non-Blocking Loop Intervals
// =============================================================================
#define SENSOR_UPDATE_MS        50      // 20 Hz sensor fusion & dead-reckoning
#define CONTROL_UPDATE_MS       50      // 20 Hz non-blocking motor/formation control
#define BROADCAST_INTERVAL_MS   200     // 5 Hz swarm state & command broadcast
#define ELECTION_INTERVAL_MS    500     // 2 Hz distributed election & consensus
#define HEARTBEAT_TIMEOUT_MS    2500    // Failover timeout (2.5 s)
#define STATUS_PRINT_MS         2000    // 0.5 Hz human/CSV telemetry output
#define LEADER_LED_BLINK_MS     200     // Fast blink on elected Master
#define TELEMETRY_CSV_MODE      1       // 1 = emit structured CSV line for HIL logging

// =============================================================================
// Multi-Criteria Scoring, Consensus & Byzantine Trust Parameters
// =============================================================================

// 4-factor composite weights (alpha + beta + gamma + delta = 1.0)
#define SCORE_ALPHA             0.45f   // Weighted sensor health
#define SCORE_BETA              0.20f   // Spatial / RSSI centroid proximity
#define SCORE_GAMMA             0.20f   // Non-linear LiPo battery state-of-charge
#define SCORE_DELTA             0.15f   // RF link quality & neighbor degree

// Hysteresis & majority-vote consensus
#define HYSTERESIS_TAU          0.075f  // Baseline anti-flapping margin
#define ADAPTIVE_HYSTERESIS     1       // Enable analytical noise-aware tau*(sigma,Q,N)
#define CONSENSUS_QUORUM        0.50f   // Majority vote requirement
#define ADAPTIVE_WEIGHTS        1       // Enable battery/link-aware dynamic weights

// Byzantine / faulty-sensor trust filter
#define TRUST_DECAY_ANOMALY     0.25f   // Penalty for implausible stuck/ erratic updates
#define TRUST_RECOVERY_RATE     0.02f   // Gradual trust recovery per clean round
#define TRUST_MIN_ELIGIBLE      0.40f   // Minimum trust required to hold leadership

// Default outdoor navigation sensor weight profile
#define WEIGHT_IMU              0.20f
#define WEIGHT_ULTRASONIC       0.15f
#define WEIGHT_IR               0.10f
#define WEIGHT_GPS              0.30f
#define WEIGHT_ENCODER          0.25f

// Arena / communication characteristic scale (metres) for proximity decay
#define SWARM_ARENA_RADIUS_M    10.0f

// Navigation & obstacle avoidance thresholds
#define MASTER_OBS_DIST_CM      22.0f
#define SLAVE_OBS_DIST_CM       15.0f
#define DEFAULT_CRUISE_PWM      175     // [0..255]
#define FORMATION_SPACING_M     0.60f   // Desired inter-robot V-formation spacing

#endif // SWARM_CONFIG_H
