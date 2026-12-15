/*
 * esp32_bucket.ino - bucket lift (linear actuator) + tilt (servo) for rover_cat.
 * Talks to rover_cat_hardware/bucket_driver.py over USB serial, 115200 baud.
 *
 * !!! ASSUMPTIONS - no ESP32 code was provided. Check every pin and value marked ASSUME. !!!
 *
 * Protocol (one command per line):
 *   L <0-1000>   actuator target in permille of the stroke (0 = fully retracted)
 *   T <deg>      servo target angle
 *   S            stop the actuator
 *   P            ping / heartbeat
 * Every 100 ms the ESP32 sends:  ST <pos_permille> <servo_deg> <moving 0/1> <homed 0/1>
 *
 * Safety: no line for HEARTBEAT_MS -> the actuator stops (servo holds its angle).
 *
 * Position of the actuator:
 *   USE_POT = 1 : read the actuator's built-in potentiometer on POT_PIN (best).
 *   USE_POT = 0 : no sensor - position is estimated from run time (STROKE_MS for the full
 *                 stroke). At power-up the actuator is driven fully retracted for
 *                 STROKE_MS + 1 s to home (the bucket goes UP). Only after that "homed" = 1.
 *
 * Needs the ESP32Servo library (Arduino Library Manager: "ESP32Servo").
 */
#include <ESP32Servo.h>

// ---------------- ASSUME: wiring ----------------
const int ACT_IN1   = 25;   // H-bridge input 1 (e.g. BTS7960 RPWM / L298N IN1)  -> EXTEND
const int ACT_IN2   = 26;   // H-bridge input 2 (e.g. BTS7960 LPWM / L298N IN2)  -> RETRACT
const int ACT_EN    = 27;   // H-bridge enable (tie high in hardware if your driver has none; set -1)
const int SERVO_PIN = 13;
const int POT_PIN   = 34;   // ADC1 pin, only if USE_POT = 1

#define USE_POT 0
const unsigned long STROKE_MS   = 8000;   // ASSUME: full-stroke time at the battery voltage (measure!)
const int  POT_RETRACTED        = 200;    // ADC reading fully retracted (USE_POT = 1, calibrate)
const int  POT_EXTENDED         = 3900;   // ADC reading fully extended
const int  TOL_PERMILLE         = 15;     // stop when this close to the target
const unsigned long HEARTBEAT_MS = 1000;
const float SERVO_MIN = 0, SERVO_MAX = 180;
const float SERVO_START_DEG = 90;         // ASSUME: servo angle for tilt = 0 rad
const float SERVO_SPEED_DEG_S = 90;       // slew limit so the sand is not flung out

Servo servo;
float servoDeg = SERVO_START_DEG, servoTarget = SERVO_START_DEG;
int   target = -1;          // permille, -1 = no target yet
float pos = 0;              // permille (estimated or measured)
int   dir = 0;              // +1 extending, -1 retracting, 0 stopped
bool  homed = false;
unsigned long lastRx = 0, lastTx = 0, lastStep = 0, homeStart = 0;
String line;

void drive(int d) {
  dir = d;
  digitalWrite(ACT_IN1, d > 0 ? HIGH : LOW);
  digitalWrite(ACT_IN2, d < 0 ? HIGH : LOW);
}

void handleLine(const String &s) {
  lastRx = millis();
  if (s.length() == 0) return;
  char c = s.charAt(0);
  if (c == 'L') {
    int v = s.substring(1).toInt();
    target = constrain(v, 0, 1000);
  } else if (c == 'T') {
    servoTarget = constrain(s.substring(1).toFloat(), SERVO_MIN, SERVO_MAX);
  } else if (c == 'S') {
    target = -1; drive(0);
  }
  // 'P' and anything else: heartbeat only
}

void setup() {
  Serial.begin(115200);
  pinMode(ACT_IN1, OUTPUT); pinMode(ACT_IN2, OUTPUT);
  if (ACT_EN >= 0) { pinMode(ACT_EN, OUTPUT); digitalWrite(ACT_EN, HIGH); }
  drive(0);
  servo.setPeriodHertz(50);
  servo.attach(SERVO_PIN, 500, 2400);
  servo.write((int)servoDeg);
#if USE_POT
  homed = true;
#else
  homeStart = millis();
  drive(-1);                 // home: fully retract (bucket up)
#endif
  lastStep = millis();
  Serial.println("INFO esp32_bucket ready");
}

void loop() {
  unsigned long now = millis();
  float dt = (now - lastStep) / 1000.0f;
  lastStep = now;

  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { line.trim(); if (line.length()) handleLine(line); line = ""; }
    else if (line.length() < 40) line += ch;
  }

#if USE_POT
  pos = constrain((analogRead(POT_PIN) - POT_RETRACTED) * 1000.0f / (POT_EXTENDED - POT_RETRACTED), 0, 1000);
#else
  if (!homed) {
    if (now - homeStart > STROKE_MS + 1000) { drive(0); pos = 0; homed = true; }
  } else {
    pos += dir * dt * 1000.0f * 1000.0f / STROKE_MS;
    pos = constrain(pos, 0, 1000);
  }
#endif

  bool alive = (now - lastRx) < HEARTBEAT_MS;
  if (homed) {
    if (!alive || target < 0) drive(0);
    else if (pos < target - TOL_PERMILLE) drive(+1);
    else if (pos > target + TOL_PERMILLE) drive(-1);
    else drive(0);
  }

  float step = SERVO_SPEED_DEG_S * dt;
  if (fabs(servoTarget - servoDeg) <= step) servoDeg = servoTarget;
  else servoDeg += (servoTarget > servoDeg ? step : -step);
  servo.write((int)roundf(servoDeg));

  if (now - lastTx >= 100) {
    lastTx = now;
    bool moving = dir != 0 || fabs(servoTarget - servoDeg) > 0.5f;
    Serial.printf("ST %d %.1f %d %d\n", (int)pos, servoDeg, moving ? 1 : 0, homed ? 1 : 0);
  }
  delay(5);
}
