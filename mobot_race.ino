/*
  MOBOT 2026 - Autonomous Line-Following Race Firmware

  Sensors: Pololu QTR-8A IR array, MPU6050 IMU, u-blox C94-M8P RTK GPS
  Actuators: Servo steering, Brushless ESC with duty-cycle governor
  Platform: ESP32

  Upload this for race day. Tune values in config.h.
*/

#include <ESP32Servo.h>
#include <Wire.h>
#include "config.h"

// ============================================================
//  Global State
// ============================================================

enum RaceState {
  STATE_IDLE,
  STATE_ARMED,
  STATE_COUNTDOWN,
  STATE_RACING,
  STATE_LINE_LOST,
  STATE_FINISHED
};

RaceState state = STATE_IDLE;
uint32_t stateEnteredAt = 0;
uint32_t raceStartTime = 0;

// Servo / ESC
Servo steer;
Servo esc;

// IR sensors
int irRaw[IR_COUNT];
int irNorm[IR_COUNT];      // Normalized 0-1000
int linePosition = LINE_CENTER;  // Weighted centroid
int lastLinePosition = LINE_CENTER;
bool lineDetected = false;
uint32_t lineLastSeen = 0;

// PID state
float pidError = 0;
float pidLastError = 0;
float pidIntegral = 0;
float pidOutput = 0;
uint32_t pidLastTime = 0;

// Throttle governor
uint32_t pulsePhaseStart = 0;

// IMU
float gyroZOffset = 0;    // Calibrated zero-rate offset
float heading = 0;        // Integrated heading (degrees)
float headingAtLineLost = 0;
uint32_t imuLastRead = 0;
bool imuReady = false;

// GPS
double gpsLat = 0;
double gpsLon = 0;
int gpsFix = 0;
bool gpsValid = false;
uint32_t gpsLastUpdate = 0;
char nmeaBuf[128];
int nmeaIdx = 0;

// ============================================================
//  IMU (MPU6050) - Raw register access, no library needed
// ============================================================

void imuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int16_t imuRead16(uint8_t reg) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)IMU_ADDR, (uint8_t)2);
  int16_t val = (Wire.read() << 8) | Wire.read();
  return val;
}

void imuInit() {
  Wire.begin(IMU_SDA, IMU_SCL);
  Wire.setClock(400000);

  // Wake up MPU6050
  imuWrite(0x6B, 0x00);  // PWR_MGMT_1: wake
  delay(10);
  imuWrite(0x1B, 0x08);  // GYRO_CONFIG: +/-500 deg/s (65.5 LSB/deg/s)
  imuWrite(0x1A, 0x03);  // CONFIG: DLPF ~43Hz bandwidth
  delay(50);

  // Calibrate gyro Z offset (car must be still!)
  Serial.print("Calibrating gyro...");
  long sum = 0;
  for (int i = 0; i < 200; i++) {
    sum += imuRead16(0x47);  // GYRO_ZOUT_H
    delay(2);
  }
  gyroZOffset = sum / 200.0f;
  Serial.printf(" offset=%.1f\n", gyroZOffset);
  imuReady = true;
}

void imuUpdate() {
  if (!imuReady) return;

  uint32_t now = micros();
  float dt = (now - imuLastRead) / 1000000.0f;
  if (dt < 0.005f) return;  // 200Hz max
  imuLastRead = now;

  int16_t rawZ = imuRead16(0x47);
  float degPerSec = (rawZ - gyroZOffset) / 65.5f;  // 500 deg/s range

  // Dead zone to prevent drift
  if (fabsf(degPerSec) < 0.5f) degPerSec = 0;

  heading += degPerSec * dt;

  // Tilt check (accelerometer X/Y)
  int16_t ax = imuRead16(0x3B);
  int16_t ay = imuRead16(0x3D);
  int16_t az = imuRead16(0x3F);
  float tilt = atan2f(sqrtf(ax*ax + ay*ay), fabsf((float)az)) * 57.296f;

  if (tilt > TILT_STOP_DEG && state == STATE_RACING) {
    Serial.println("!!! TILT STOP !!!");
    enterState(STATE_FINISHED);
  }
}

// ============================================================
//  GPS (NMEA parsing - no library)
// ============================================================

// Convert NMEA ddmm.mmmmm to decimal degrees
double nmeaToDecimal(const char* str, char dir) {
  double raw = atof(str);
  int deg = (int)(raw / 100);
  double min = raw - deg * 100;
  double dec = deg + min / 60.0;
  if (dir == 'S' || dir == 'W') dec = -dec;
  return dec;
}

void parseGGA(char* sentence) {
  // $GNGGA,hhmmss.ss,lat,N,lon,W,fix,sats,hdop,alt,M,...
  char* tok = strtok(sentence, ",");
  int field = 0;
  char latStr[16] = "", lonStr[16] = "";
  char latDir = 'N', lonDir = 'W';

  while (tok) {
    switch (field) {
      case 2: strncpy(latStr, tok, 15); break;
      case 3: latDir = tok[0]; break;
      case 4: strncpy(lonStr, tok, 15); break;
      case 5: lonDir = tok[0]; break;
      case 6: gpsFix = atoi(tok); break;
    }
    tok = strtok(NULL, ",");
    field++;
  }

  if (strlen(latStr) > 0 && strlen(lonStr) > 0 && gpsFix > 0) {
    gpsLat = nmeaToDecimal(latStr, latDir);
    gpsLon = nmeaToDecimal(lonStr, lonDir);
    gpsValid = true;
    gpsLastUpdate = millis();
  }
}

void gpsUpdate() {
  while (Serial2.available()) {
    char c = Serial2.read();
    if (c == '$') {
      nmeaIdx = 0;
    }
    if (nmeaIdx < (int)sizeof(nmeaBuf) - 1) {
      nmeaBuf[nmeaIdx++] = c;
    }
    if (c == '\n' && nmeaIdx > 6) {
      nmeaBuf[nmeaIdx] = '\0';
      if (strncmp(nmeaBuf, "$GNGGA", 6) == 0 ||
          strncmp(nmeaBuf, "$GPGGA", 6) == 0) {
        parseGGA(nmeaBuf);
      }
      nmeaIdx = 0;
    }
  }
}

// Haversine distance in meters
double gpsDistanceTo(double lat2, double lon2) {
  double dLat = (lat2 - gpsLat) * 0.01745329252;
  double dLon = (lon2 - gpsLon) * 0.01745329252;
  double a = sin(dLat/2) * sin(dLat/2) +
             cos(gpsLat * 0.01745329252) * cos(lat2 * 0.01745329252) *
             sin(dLon/2) * sin(dLon/2);
  return 6371000.0 * 2.0 * atan2(sqrt(a), sqrt(1-a));
}

// Returns steering bias from nearest active decision point, or 0
int gpsDecisionBias() {
  if (!gpsValid || DECISION_POINT_COUNT == 0) return 0;
  if (millis() - gpsLastUpdate > 2000) return 0;  // Stale fix

  for (int i = 0; i < DECISION_POINT_COUNT; i++) {
    double dist = gpsDistanceTo(decisionPoints[i].lat, decisionPoints[i].lon);
    if (dist < DECISION_RADIUS_M) {
      return decisionPoints[i].steerBias;
    }
  }
  return 0;
}

// ============================================================
//  IR Sensor Reading & Line Position
// ============================================================

void irRead() {
  for (int i = 0; i < IR_COUNT; i++) {
    // Average 4 reads for noise reduction
    long sum = 0;
    for (int j = 0; j < 4; j++) {
      sum += analogRead(IR_PINS[i]);
    }
    irRaw[i] = sum / 4;
  }
}

void irNormalize() {
  for (int i = 0; i < IR_COUNT; i++) {
    int val = irRaw[i];
    int lo = IR_CAL_MIN[i];
    int hi = IR_CAL_MAX[i];

    // Clamp and normalize to 0-1000
    if (hi == lo) {
      irNorm[i] = 0;
    } else {
      int norm = (long)(val - lo) * 1000 / (hi - lo);
      irNorm[i] = constrain(norm, 0, 1000);
    }

    // Flip if white reads lower
    if (!IR_WHITE_HIGH) {
      irNorm[i] = 1000 - irNorm[i];
    }
  }
}

void irComputePosition() {
  long weightedSum = 0;
  long totalSum = 0;

  for (int i = 0; i < IR_COUNT; i++) {
    weightedSum += (long)irNorm[i] * i * 1000;
    totalSum += irNorm[i];
  }

  if (totalSum > LINE_LOST_THRESHOLD) {
    linePosition = weightedSum / totalSum;
    lastLinePosition = linePosition;
    lineDetected = true;
    lineLastSeen = millis();
  } else {
    lineDetected = false;
    // Keep lastLinePosition for recovery steering direction
  }
}

// ============================================================
//  PID Steering Controller
// ============================================================

float pidCompute() {
  uint32_t now = micros();
  float dt = (now - pidLastTime) / 1000000.0f;
  if (dt < 0.001f) dt = 0.001f;  // Sanity
  pidLastTime = now;

  pidError = linePosition - LINE_CENTER;

  // Proportional
  float P = STEER_KP * pidError;

  // Integral (with anti-windup)
  pidIntegral += pidError * dt;
  pidIntegral = constrain(pidIntegral, -PID_INTEGRAL_MAX, PID_INTEGRAL_MAX);
  float I = STEER_KI * pidIntegral;

  // Derivative
  float D = STEER_KD * (pidError - pidLastError) / dt;
  pidLastError = pidError;

  pidOutput = P + I + D;
  return pidOutput;
}

void applySteeringPID(float output) {
  // Add GPS decision point bias
  output += gpsDecisionBias();

  // Map PID output to servo microseconds
  // Positive output = line is right of center = steer right
  int steerUs = STEER_CENTER_US + (int)output;
  steerUs = constrain(steerUs, STEER_LEFT_US, STEER_RIGHT_US);
  steer.writeMicroseconds(steerUs);
}

// ============================================================
//  IMU Heading Hold (used during LINE_LOST)
// ============================================================

void applyHeadingHold() {
  float headingError = heading - headingAtLineLost;

  // Simple PD on heading
  float correction = IMU_HEADING_KP * headingError;
  // (Derivative is implicitly handled by gyro rate damping)

  int steerUs = STEER_CENTER_US - (int)correction;  // Negative: correct back
  steerUs = constrain(steerUs, STEER_LEFT_US, STEER_RIGHT_US);
  steer.writeMicroseconds(steerUs);
}

// ============================================================
//  Throttle Governor (duty-cycle pulsing)
// ============================================================

void applyThrottle(int speedPct) {
  if (speedPct <= 0) {
    esc.writeMicroseconds(ESC_NEUTRAL_US);
    return;
  }

  speedPct = constrain(speedPct, 0, MAX_SPEED_PCT);

  uint32_t now = millis();
  uint32_t elapsed = now - pulsePhaseStart;

  if (elapsed >= PULSE_PERIOD_MS) {
    pulsePhaseStart = now;
    elapsed = 0;
  }

  uint32_t onTime = (uint32_t)PULSE_PERIOD_MS * speedPct / 100;

  if (elapsed < onTime) {
    esc.writeMicroseconds(ESC_MIN_MOVE_US);
  } else {
    esc.writeMicroseconds(ESC_NEUTRAL_US);
  }
}

// Compute desired speed based on steering error magnitude
int computeSpeed() {
  float absError = fabsf(pidError);

  if (absError < 500) {
    // Straight - full speed
    return BASE_SPEED_PCT;
  } else if (absError < 1500) {
    // Moderate curve - interpolate
    int range = BASE_SPEED_PCT - TURN_SPEED_PCT;
    return BASE_SPEED_PCT - (int)(range * (absError - 500) / 1000);
  } else {
    // Sharp curve
    return TURN_SPEED_PCT;
  }
}

// ============================================================
//  State Machine
// ============================================================

void enterState(RaceState newState) {
  state = newState;
  stateEnteredAt = millis();

  switch (newState) {
    case STATE_IDLE:
      Serial.println("[STATE] IDLE");
      applyThrottle(0);
      steer.writeMicroseconds(STEER_CENTER_US);
      break;

    case STATE_ARMED:
      Serial.println("[STATE] ARMED - Press button to start");
      applyThrottle(0);
      break;

    case STATE_COUNTDOWN:
      Serial.println("[STATE] COUNTDOWN...");
      break;

    case STATE_RACING:
      Serial.println("[STATE] RACING!");
      raceStartTime = millis();
      pidIntegral = 0;
      pidLastError = 0;
      pidLastTime = micros();
      lineLastSeen = millis();
      break;

    case STATE_LINE_LOST:
      Serial.println("[STATE] LINE LOST - holding heading");
      headingAtLineLost = heading;
      break;

    case STATE_FINISHED:
      Serial.println("[STATE] FINISHED");
      applyThrottle(0);
      steer.writeMicroseconds(STEER_CENTER_US);
      esc.writeMicroseconds(ESC_NEUTRAL_US);
      break;
  }
}

// ============================================================
//  Main State Handlers
// ============================================================

void handleIdle() {
  // Wait for serial command 'a' to arm, or just go straight to armed
  if (Serial.available() && Serial.read() == 'a') {
    enterState(STATE_ARMED);
  }
  // Auto-arm after boot + ESC arm delay
  if (millis() - stateEnteredAt > ARM_ESC_DELAY_MS + 500) {
    enterState(STATE_ARMED);
  }
}

void handleArmed() {
  // Wait for button press
  if (digitalRead(START_BTN_PIN) == LOW) {
    delay(50);  // Debounce
    if (digitalRead(START_BTN_PIN) == LOW) {
      enterState(STATE_COUNTDOWN);
    }
  }
  // Also accept serial 'g' for go
  if (Serial.available() && Serial.read() == 'g') {
    enterState(STATE_COUNTDOWN);
  }
}

void handleCountdown() {
  uint32_t elapsed = millis() - stateEnteredAt;

  // Flash built-in LED during countdown
  static uint32_t lastBlink = 0;
  if (millis() - lastBlink > 200) {
    lastBlink = millis();
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
  }

  // Print countdown
  int remaining = (COUNTDOWN_MS - elapsed) / 1000 + 1;
  static int lastPrint = -1;
  if (remaining != lastPrint) {
    Serial.printf("  %d...\n", remaining);
    lastPrint = remaining;
  }

  if (elapsed >= COUNTDOWN_MS) {
    digitalWrite(LED_BUILTIN, HIGH);
    enterState(STATE_RACING);
  }
}

void handleRacing() {
  // Race timeout check
  if (millis() - raceStartTime > RACE_TIMEOUT_MS) {
    Serial.println("Race timeout (4 min)");
    enterState(STATE_FINISHED);
    return;
  }

  // Read sensors
  irRead();
  irNormalize();
  irComputePosition();

  if (lineDetected) {
    // Normal line following
    float steerOut = pidCompute();
    applySteeringPID(steerOut);
    applyThrottle(computeSpeed());
  } else {
    // Line lost - switch to line-lost state
    enterState(STATE_LINE_LOST);
  }
}

void handleLineLost() {
  uint32_t lostDuration = millis() - lineLastSeen;

  // Check timeout
  if (lostDuration > LINE_LOST_TIMEOUT_MS) {
    Serial.printf("Line lost for %lums - stopping\n", lostDuration);
    enterState(STATE_FINISHED);
    return;
  }

  // Race timeout check
  if (millis() - raceStartTime > RACE_TIMEOUT_MS) {
    enterState(STATE_FINISHED);
    return;
  }

  // Keep reading sensors
  irRead();
  irNormalize();
  irComputePosition();

  if (lineDetected) {
    // Line recovered!
    Serial.printf("Line recovered after %lums\n", lostDuration);
    enterState(STATE_RACING);
    return;
  }

  // Hold heading with IMU
  if (imuReady) {
    applyHeadingHold();
  } else {
    // No IMU - bias steering toward last known line direction
    int bias = (lastLinePosition > LINE_CENTER) ? 30 : -30;
    steer.writeMicroseconds(STEER_CENTER_US + bias);
  }

  // Crawl forward slowly
  applyThrottle(CRAWL_SPEED_PCT);
}

// ============================================================
//  Debug Output
// ============================================================

void printDebug() {
  static uint32_t lastDebug = 0;
  if (millis() - lastDebug < 200) return;  // 5Hz debug output
  lastDebug = millis();

  if (state == STATE_RACING || state == STATE_LINE_LOST) {
    Serial.printf("pos:%d err:%.0f steer:%.0f spd:%d %s",
      linePosition, pidError, pidOutput, computeSpeed(),
      lineDetected ? "LINE" : "LOST");

    if (gpsValid) {
      Serial.printf(" gps:%.7f,%.7f fix:%d", gpsLat, gpsLon, gpsFix);
    }

    Serial.printf(" hdg:%.1f t:%lus\n",
      heading, (millis() - raceStartTime) / 1000);
  }
}

// ============================================================
//  Setup
// ============================================================

void setup() {
  Serial.begin(115200);
  Serial.println("\n=== MOBOT 2026 Race Firmware ===\n");

  // LED
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  // Start button
  pinMode(START_BTN_PIN, INPUT_PULLUP);

  // IR sensor pins
  analogReadResolution(12);
  for (int i = 0; i < IR_COUNT; i++) {
    pinMode(IR_PINS[i], INPUT);
  }

  // Steering servo
  steer.setPeriodHertz(50);
  steer.attach(STEER_PIN, 500, 2500);
  steer.writeMicroseconds(STEER_CENTER_US);

  // ESC
  esc.setPeriodHertz(50);
  esc.attach(ESC_PIN, 500, 2500);
  esc.writeMicroseconds(ESC_NEUTRAL_US);
  Serial.println("Arming ESC...");
  delay(ARM_ESC_DELAY_MS);
  Serial.println("ESC armed.");

  // IMU
  imuInit();

  // GPS
  Serial2.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Serial.println("GPS serial started");

  // Quick IR sanity check
  irRead();
  Serial.print("IR raw: ");
  for (int i = 0; i < IR_COUNT; i++) {
    Serial.printf("%d ", irRaw[i]);
  }
  Serial.println();

  Serial.println("\nReady. Press button or send 'g' to start race.\n");
  enterState(STATE_IDLE);
}

// ============================================================
//  Main Loop (~200Hz target)
// ============================================================

void loop() {
  uint32_t loopStart = micros();

  // Always update IMU and GPS
  imuUpdate();
  gpsUpdate();

  // State machine
  switch (state) {
    case STATE_IDLE:      handleIdle(); break;
    case STATE_ARMED:     handleArmed(); break;
    case STATE_COUNTDOWN: handleCountdown(); break;
    case STATE_RACING:    handleRacing(); break;
    case STATE_LINE_LOST: handleLineLost(); break;
    case STATE_FINISHED:  break;  // Do nothing, wait for reset
  }

  // Debug output
  printDebug();

  // Loop timing - maintain consistent rate
  uint32_t elapsed = micros() - loopStart;
  if (elapsed < LOOP_PERIOD_US) {
    delayMicroseconds(LOOP_PERIOD_US - elapsed);
  }
}
