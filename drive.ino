#include <Wire.h>
#include <Adafruit_MotorShield.h>
#include <IRremote.h>
#include "utility/Adafruit_MS_PWMServoDriver.h"

// ---------------- CONFIG / TUNE ----------------
const uint8_t MODE_LINE_CODE     = 22;
const uint8_t MODE_MANUAL_CODE   = 25;

const uint8_t SPEED_HALF_CODE    = 8; // 7
const uint8_t SPEED_NORMAL_CODE  = 28;
const uint8_t SPEED_DOUBLE_CODE  = 90;

const uint8_t MAN_FORWARD_CODE = 70;
const uint8_t MAN_LEFT_CODE    = 68;
const uint8_t MAN_BACK_CODE    = 21;
const uint8_t MAN_RIGHT_CODE   = 67;

// Motor / sensor / misc
const byte IR_RECEIVE_PIN = 12;       // IR receiver pin
const int IRPin[4] = {A0, A1, A2, A3}; // sensors left->right: far-left, close-left, close-right, far-right

const int LINE_THRESHOLD = 450;       // analog threshold
//const int BASE_SPEED_DEFAULT = 166/2;   // default base speed
const int BASE_SPEED_DEFAULT = 70;   // default base speed
const unsigned long IGNORE_DURATION_MS = 1UL; // ignore opposite close sensor

// PID / control loop
float kp = 82.0f;
float ki = 0.0f;
float kd = 0.01f;
const unsigned long CONTROL_MS = 30; // control loop ~33 Hz

// Safety
const unsigned long MANUAL_COMMAND_TIMEOUT = 250; // ms: stop motors if no manual command recently

// ------------------------------------------------

Adafruit_MotorShield AFMS = Adafruit_MotorShield();
Adafruit_DCMotor *leftMotor  = AFMS.getMotor(1);
Adafruit_DCMotor *rightMotor = AFMS.getMotor(3);

enum Mode { LINE_FOLLOWING, MANUAL_CONTROL };
Mode current_mode = MANUAL_CONTROL;

int sensorVals[4];
float speed_multiplier = 1.0f;

// ignore-opposite timers
unsigned long ignoreCloseRightUntil = 0; // when to stop ignoring close-right (index 2)
unsigned long ignoreCloseLeftUntil  = 0; // when to stop ignoring close-left (index 1)

// PID state
unsigned long lastControlMs = 0;
float integral = 0.0f;
float lastError = 0.0f;
const float I_MAX = 200.0f; // integral clamp

// manual command timing
unsigned long lastManualCommandTime = 0;

// weights left->right for 4 sensors (far-left, close-left, close-right, far-right)
int weights4[4] = {-3, -1, 1, 3};

void setup() {
  Serial.begin(115200);
  AFMS.begin();
  IrReceiver.begin(IR_RECEIVE_PIN, ENABLE_LED_FEEDBACK);
  for (int i = 0; i < 4; ++i) pinMode(IRPin[i], INPUT);

  lastControlMs = millis();
  Serial.println("=== PID Line Follower (4 sensors) ===");
}

void loop() {

  handleRemote();
  for (int i = 0; i < 4; ++i) {
    sensorVals[i] = analogRead(IRPin[i]);
  }

//Act according to mode
  if (current_mode == LINE_FOLLOWING) {
    lineFollowingStep();
  } else {
    // manual control mode
    ensureStopIfNoManualCommand();
  }

  // debug print
  static unsigned long lastDbg = 0;
  if (millis() - lastDbg > 500) {
    lastDbg = millis();
    Serial.print("Mode: ");
    Serial.print(current_mode == LINE_FOLLOWING ? "LINE" : "MANUAL");
    Serial.print(" | speedMul=");
    Serial.print(speed_multiplier);
    Serial.print(" | sensors: ");
    for (int i = 0; i < 4; ++i) {
      Serial.print(sensorVals[i]);
      if (i < 3) Serial.print(" | ");
    }
    Serial.println();
  }
}

// ----------------- IR / Remote handling -----------------
void handleRemote() {
  if (!IrReceiver.decode()) return;
  uint8_t cmd = IrReceiver.decodedIRData.command;
  // Print for learning
  Serial.print("IR cmd: dec=");
  Serial.print(cmd);
  Serial.print(" hex=0x");
  Serial.println(cmd, HEX);

  IrReceiver.resume(); // ready for next

  // MODE switching
  if (cmd == MODE_LINE_CODE) {
    current_mode = LINE_FOLLOWING;
    Serial.println("Mode -> LINE_FOLLOWING");
    return;
  } else if (cmd == MODE_MANUAL_CODE) {
    current_mode = MANUAL_CONTROL;
    Serial.println("Mode -> MANUAL_CONTROL");
    return;
  }

  // Speed control
  if (cmd == SPEED_HALF_CODE) {
    speed_multiplier = 0.5f;
    Serial.println("Speed -> HALF");
    return;
  } else if (cmd == SPEED_NORMAL_CODE) {
    speed_multiplier = 1.0f;
    Serial.println("Speed -> NORMAL");
    return;
  } else if (cmd == SPEED_DOUBLE_CODE) {
    speed_multiplier = 2.0f;
    Serial.println("Speed -> DOUBLE");
    return;
  }

  // Manual movement commands (handled only in MANUAL_CONTROL)
  if (current_mode == MANUAL_CONTROL) {
    lastManualCommandTime = millis();
    int speed = (int)(BASE_SPEED_DEFAULT * speed_multiplier);
    speed = constrain(speed, 0, 255);

    if (cmd == MAN_FORWARD_CODE) {
      driveBoth(speed, FORWARD);
      Serial.println("Manual: FORWARD");
      return;
    } else if (cmd == MAN_BACK_CODE) {
      driveBoth(speed, BACKWARD);
      Serial.println("Manual: BACKWARD");
      return;
    } else if (cmd == MAN_LEFT_CODE) {
      // pivot left
      setMotorSpeed(leftMotor, speed, BACKWARD);
      setMotorSpeed(rightMotor, speed, FORWARD);
      Serial.println("Manual: LEFT");
      return;
    } else if (cmd == MAN_RIGHT_CODE) {
      // pivot right
      setMotorSpeed(leftMotor, speed, FORWARD);
      setMotorSpeed(rightMotor, speed, BACKWARD);
      Serial.println("Manual: RIGHT");
      return;
    } else {
      // unknown manual button - ignore
      return;
    }
  }
}

// Stop motors if no manual command for a short time
void ensureStopIfNoManualCommand() {
  if (millis() - lastManualCommandTime > MANUAL_COMMAND_TIMEOUT) {
    stopMotors();
  }
}

// ----------------- Line follower (PID) -----------------
void lineFollowingStep() {
  unsigned long now = millis();
  // run control at fixed interval
  if (now - lastControlMs < CONTROL_MS) return;
  float dt = (now - lastControlMs) / 1000.0f;
  lastControlMs = now;

  // ignore logic: far-left (index 0) -> ignore close-right (index 2)
  if (sensorVals[0] < LINE_THRESHOLD) {
    ignoreCloseRightUntil = now + IGNORE_DURATION_MS;
    Serial.println("Far-left triggered -> ignoring close-right briefly");
  }
  // far-right (index 3) -> ignore close-left (index 1)
  if (sensorVals[3] < LINE_THRESHOLD) {
    ignoreCloseLeftUntil = now + IGNORE_DURATION_MS;
    Serial.println("Far-right triggered -> ignoring close-left briefly");
  }

  // normalize sensor analog values to strengths 0..1 (assumes smaller reading = darker line)
  float strengths[4];
  for (int i = 0; i < 4; ++i) {
    strengths[i] = (1023.0f - (float)sensorVals[i]) / 1023.0f;
    if (strengths[i] < 0.0f) strengths[i] = 0.0f;
    if (strengths[i] > 1.0f) strengths[i] = 1.0f;
  }

  // apply ignore windows
  if (now < ignoreCloseRightUntil) strengths[2] = 0.0f; // ignore close-right (index 2)
  if (now < ignoreCloseLeftUntil)  strengths[1] = 0.0f; // ignore close-left (index 1)

  // compute weighted average error
  float weightedSum = 0.0f;
  float sumStrength = 0.0f;
  for (int i = 0; i < 4; ++i) {
    weightedSum += strengths[i] * (float)weights4[i];
    sumStrength += strengths[i];
  }

  float error = 0.0f;
  if (sumStrength > 1e-6f) {
    error = weightedSum / sumStrength; // negative => line is left; positive => right
  } else {
    // lost-line fallback: bias toward last known error to help reacquire
    error = lastError * 0.8f;
  }

  // PID (PD recommended): integrate, clamp, derivative
  integral += error * dt;
  if (integral > I_MAX) integral = I_MAX;
  if (integral < -I_MAX) integral = -I_MAX;

  float derivative = 0.0f;
  if (dt > 0.0f) derivative = (error - lastError) / dt;

  const float bias = 5.0f;
  float correction = (kp * error + ki * integral + kd * derivative) + bias; // positive -> steer right

  lastError = error;

  // map correction to signed motor speeds
  int base = (int)(BASE_SPEED_DEFAULT * speed_multiplier);
  base = constrain(base, 0, 255);

  int left = base - (int)correction;
  int right = base + (int)correction;

  // clamp signed speeds to [-255, 255]
  left = constrain(left, -150, 150);
  right = constrain(right, -150, 150);

  applyMotorFromSignedSpeed(leftMotor, left);
  applyMotorFromSignedSpeed(rightMotor, right);

//  // debug a bit
//  Serial.print("err=");
//  Serial.print(error, 3);
//  Serial.print(" corr=");
//  Serial.print(correction, 1);
//  Serial.print(" L=");
//  Serial.print(left);
//  Serial.print(" R=");
//  Serial.println(right);

 Serial.print("Left commanded: ");
 Serial.println(left);
 Serial.print("Right commanded: ");
 Serial.println(right);

Serial.print("sensors: ");
for (int i = 0; i < 4; ++i) {
  Serial.print(sensorVals[i]);
  if (i < 3) Serial.print(" | ");
}
Serial.println();}

// ----------------- Motor helpers -----------------
void setMotorSpeed(Adafruit_DCMotor* m, int speed, uint8_t dir) {
  if (dir == FORWARD) {
      dir = BACKWARD;
    } else {
      dir = FORWARD;
      }
//  if (m == leftMotor){
//      speed = speed/1.3;
//      }
  speed = constrain(speed, 0, 255);
  m->setSpeed(speed);
  m->run(dir);
}

void applyMotorFromSignedSpeed(Adafruit_DCMotor* m, int signedSpeed) {
  if (signedSpeed >= 0) {
    setMotorSpeed(m, signedSpeed, FORWARD);
  } else {
    setMotorSpeed(m, -signedSpeed, BACKWARD);
  }
}

void driveBoth(int speed, uint8_t dir) {
  setMotorSpeed(leftMotor, speed, dir);
  setMotorSpeed(rightMotor, speed, dir);
}

void stopMotors() {
  leftMotor->setSpeed(0);
  rightMotor->setSpeed(0);
  // keep motors in FORWARD to be safe
  leftMotor->run(FORWARD);
  rightMotor->run(FORWARD);
}
