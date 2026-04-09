#ifndef CONFIG_H
#define CONFIG_H

// ============================================================
//  MOBOT 2026 - Master Configuration
//  Tune these values on the bench and on-course.
// ============================================================

// ---- Pin Assignments ----
#define STEER_PIN       18
#define ESC_PIN         19

// QTR-8A IR array (leftmost -> rightmost as mounted)
#define IR_COUNT        8
const uint8_t IR_PINS[IR_COUNT] = {32, 33, 34, 35, 36, 39, 25, 26};

// MPU6050 IMU (I2C)
#define IMU_SDA         21
#define IMU_SCL         22
#define IMU_ADDR        0x68

// GPS rover UART
#define GPS_RX_PIN      16   // ESP32 RX2 <- rover TX
#define GPS_TX_PIN      17   // ESP32 TX2 -> rover RX
#define GPS_BAUD        9600

// Start button
#define START_BTN_PIN   4    // Internal pullup, active LOW

// Status LED (ESP32 DevKit onboard LED, adjust if different)
#ifndef LED_BUILTIN
#define LED_BUILTIN     2
#endif

// ---- Servo / ESC Limits ----
#define STEER_LEFT_US   1250
#define STEER_CENTER_US 1750
#define STEER_RIGHT_US  2250

#define ESC_NEUTRAL_US  1500
#define ESC_MIN_MOVE_US 1560   // CALIBRATE: minimum PWM that moves the car
#define ESC_FWD_MAX_US  1700

// ---- Throttle Governor ----
#define PULSE_PERIOD_MS   80   // Duty-cycle period (ms)
#define BASE_SPEED_PCT    25   // Straight-line speed (0-100)
#define TURN_SPEED_PCT    15   // Speed during curves
#define CRAWL_SPEED_PCT   10   // Speed during line-lost recovery
#define MAX_SPEED_PCT     50   // Absolute max duty (tune up as confidence grows)

// ---- IR Sensor Calibration ----
// Set these after running ir_calibrate.ino on actual surface.
// Default assumes higher reading = more reflective (white).
// Flip IR_WHITE_HIGH to false if your sensor reads lower on white.
#define IR_WHITE_HIGH   true

// Per-sensor calibration (dark surface min, white line max)
// These are placeholder defaults - MUST be recalibrated.
int IR_CAL_MIN[IR_COUNT] = {0, 0, 0, 0, 0, 0, 0, 0};
int IR_CAL_MAX[IR_COUNT] = {4095, 4095, 4095, 4095, 4095, 4095, 4095, 4095};

#define LINE_LOST_THRESHOLD  800   // sum of normalized sensors below this = line lost
#define LINE_FOUND_THRESHOLD 1500  // sum above this = line re-acquired

// ---- PID Steering ----
#define STEER_KP   0.15f
#define STEER_KI   0.0001f
#define STEER_KD   2.0f
#define PID_INTEGRAL_MAX  5000.0f  // Anti-windup clamp

// Line position: 0 = far left, 3500 = center, 7000 = far right
#define LINE_CENTER  3500

// ---- IMU ----
#define IMU_HEADING_KP   1.5f    // PID P for heading hold during line-lost
#define IMU_HEADING_KD   0.3f    // PID D for heading hold
#define TILT_STOP_DEG    45.0f   // Emergency stop if tilted beyond this

// ---- GPS Decision Points ----
// Fill these in tomorrow morning by walking the course with the rover.
// Each entry: lat, lon, steering bias (-500 = hard left, +500 = hard right)
#define DECISION_POINT_COUNT  0  // Set to actual count when waypoints collected

struct DecisionPoint {
  double lat;
  double lon;
  int steerBias;      // Added to PID output when near this point
};

DecisionPoint decisionPoints[1] = {
  // {40.44300, -79.94500, -300},  // Example: fork near gate 9, bias left
};

#define DECISION_RADIUS_M  3.0   // Activate bias within this radius (meters)

// ---- Race Timing ----
#define COUNTDOWN_MS     3000    // Countdown after button press
#define RACE_TIMEOUT_MS  240000  // 4 minutes max
#define LINE_LOST_TIMEOUT_MS  1500  // Stop if line lost this long
#define ARM_ESC_DELAY_MS 3000   // ESC arming delay at boot

// ---- Loop Timing ----
#define LOOP_PERIOD_US   5000   // 200Hz main loop target

#endif // CONFIG_H
