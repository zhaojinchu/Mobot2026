/*
  IR Calibration Tool for Pololu QTR-8A

  Reads all 8 IR sensors and prints values to Serial Monitor.
  Use this to determine calibration min/max for config.h.

  Instructions:
  1. Upload and open Serial Monitor at 115200
  2. Place car on BARE CONCRETE (dark surface) -> note the values
  3. Place car on WHITE LINE -> note the values
  4. Press 'd' to snapshot dark values, 'w' to snapshot white values
  5. Press 'p' to print calibration arrays ready for config.h
  6. Press 'c' to toggle continuous 20Hz output
*/

#include "config.h"

int darkVals[IR_COUNT]  = {0};
int whiteVals[IR_COUNT] = {0};
bool continuous = true;

void setup() {
  Serial.begin(115200);
  delay(500);

  // Configure IR pins as analog input
  for (int i = 0; i < IR_COUNT; i++) {
    pinMode(IR_PINS[i], INPUT);
  }

  // ESP32 ADC: 12-bit default (0-4095)
  analogReadResolution(12);

  Serial.println("=== QTR-8A IR Calibration Tool ===");
  Serial.println("Commands:");
  Serial.println("  d = snapshot DARK (concrete) values");
  Serial.println("  w = snapshot WHITE (line) values");
  Serial.println("  p = print config.h arrays");
  Serial.println("  c = toggle continuous output");
  Serial.println("  s = single read");
  Serial.println("==================================");
  Serial.println();
}

void readSensors(int* vals) {
  for (int i = 0; i < IR_COUNT; i++) {
    // Average 8 reads for stability
    long sum = 0;
    for (int j = 0; j < 8; j++) {
      sum += analogRead(IR_PINS[i]);
    }
    vals[i] = sum / 8;
  }
}

void printSensors(int* vals) {
  for (int i = 0; i < IR_COUNT; i++) {
    Serial.printf("S%d:%4d ", i, vals[i]);
  }
  Serial.println();
}

void printBar(int* vals) {
  // Visual bar chart
  for (int i = 0; i < IR_COUNT; i++) {
    int bars = vals[i] * 20 / 4095;
    Serial.printf("S%d [", i);
    for (int b = 0; b < 20; b++) {
      Serial.print(b < bars ? '#' : ' ');
    }
    Serial.printf("] %4d\n", vals[i]);
  }
  Serial.println();
}

void printConfigArrays() {
  Serial.println("\n// Paste these into config.h:");

  Serial.print("int IR_CAL_MIN[IR_COUNT] = {");
  for (int i = 0; i < IR_COUNT; i++) {
    int lo = min(darkVals[i], whiteVals[i]);
    Serial.printf("%d%s", lo, i < IR_COUNT - 1 ? ", " : "");
  }
  Serial.println("};");

  Serial.print("int IR_CAL_MAX[IR_COUNT] = {");
  for (int i = 0; i < IR_COUNT; i++) {
    int hi = max(darkVals[i], whiteVals[i]);
    Serial.printf("%d%s", hi, i < IR_COUNT - 1 ? ", " : "");
  }
  Serial.println("};");

  // Determine polarity
  long darkSum = 0, whiteSum = 0;
  for (int i = 0; i < IR_COUNT; i++) {
    darkSum += darkVals[i];
    whiteSum += whiteVals[i];
  }
  Serial.printf("\n// White reads %s than dark\n",
    whiteSum > darkSum ? "HIGHER" : "LOWER");
  Serial.printf("#define IR_WHITE_HIGH  %s\n",
    whiteSum > darkSum ? "true" : "false");

  // Print separation quality
  Serial.println("\n// Sensor separation (higher = better, want >500):");
  for (int i = 0; i < IR_COUNT; i++) {
    int sep = abs(whiteVals[i] - darkVals[i]);
    Serial.printf("  S%d: %d %s\n", i, sep, sep < 300 ? "!! WEAK" : sep < 500 ? "OK" : "GOOD");
  }
  Serial.println();
}

void loop() {
  int vals[IR_COUNT];

  // Handle serial commands
  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'd':
        readSensors(darkVals);
        Serial.println(">>> DARK snapshot captured:");
        printBar(darkVals);
        break;
      case 'w':
        readSensors(whiteVals);
        Serial.println(">>> WHITE snapshot captured:");
        printBar(whiteVals);
        break;
      case 'p':
        printConfigArrays();
        break;
      case 'c':
        continuous = !continuous;
        Serial.printf("Continuous output: %s\n", continuous ? "ON" : "OFF");
        break;
      case 's':
        readSensors(vals);
        printBar(vals);
        break;
    }
  }

  // Continuous output at ~20Hz
  if (continuous) {
    readSensors(vals);
    printSensors(vals);
    delay(50);
  } else {
    delay(10);
  }
}
