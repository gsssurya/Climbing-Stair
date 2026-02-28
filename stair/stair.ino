#include <Arduino.h>
#include <Wire.h>
#include <ADXL345.h>

#define motorLeftIN1 8
#define motorLeftIN2 6
#define motorLeftPWM 5

#define motorRightIN1 4
#define motorRightIN2 3
#define motorRightPWM 2

#define joyStickXPin A0
#define joyStickYPin A1
#define joyStickSwitchPin 53

#define motorSpeedPin A2

String serialCommand = "";

bool remoteEnabled = true;

int16_t joystickXValue = 0;
int16_t joystickYValue = 0;
bool joystickSwitchState = false;
bool wasJoystickSwitchState = false;

int16_t motorSpeed = 0;
int16_t count_speed = 0;

bool autoForward = false;
bool autoReverse = false;

uint8_t mode = 0;

int16_t accel_pitch, accel_roll;

ADXL345 accelerometer;

void Control_Mode();
void Mode_Manual();
void AccelData();
void Mode_Auto();
void MotorForward(int speed);
void MotorReverse(int speed);
void MotorTurnLeft(int speed);
void MotorTurnRight(int speed);
void MotorStop();
void CheckSerialCommand();

void setup() {
  Serial.begin(115200);
  Wire.begin();

  pinMode(motorLeftIN1, OUTPUT);
  pinMode(motorLeftIN2, OUTPUT);
  pinMode(motorRightIN1, OUTPUT);
  pinMode(motorRightIN2, OUTPUT);
  pinMode(joyStickSwitchPin, INPUT_PULLUP);

  if (!accelerometer.begin()) {
    Serial.println("ADXL345 tidak ditemukan!");
    delay(500);
  }

  accelerometer.setRange(ADXL345_RANGE_16G);
}

void loop() {
  CheckSerialCommand();
  Control_Mode();
  AccelData();
}

/* ================= SERIAL COMMAND ================= */

void CheckSerialCommand() {
  if (Serial.available()) {
    serialCommand = Serial.readStringUntil('\n');
    serialCommand.trim();

    if (serialCommand.equalsIgnoreCase("allow")) {
      remoteEnabled = true;
      Serial.println("Forward ENABLED");
    } 
    else if (serialCommand.equalsIgnoreCase("stop")) {
      remoteEnabled = false;
      Serial.println("Forward BLOCKED (Obstacle Detected)");
    }
  }
}

/* ================= MODE CONTROL ================= */

void Control_Mode() {

  joystickXValue = analogRead(joyStickXPin);
  joystickYValue = analogRead(joyStickYPin);
  joystickSwitchState = !digitalRead(joyStickSwitchPin);

  motorSpeed = map(analogRead(motorSpeedPin), 0, 1023, 255, 0);

  if (joystickSwitchState && !wasJoystickSwitchState) mode++;
  wasJoystickSwitchState = joystickSwitchState;

  if (mode == 0) {
    Mode_Manual();
    autoForward = false;
    autoReverse = false;
  }

  if (mode == 1) Mode_Auto();
  if (mode > 1) mode = 0;
}

/* ================= MANUAL MODE ================= */

void Mode_Manual() {

  if (joystickXValue > 900) {
    MotorForward(count_speed >= motorSpeed ? count_speed = motorSpeed : count_speed += 5);
  } 
  else if (joystickXValue < 100) {
    MotorReverse(count_speed >= motorSpeed ? count_speed = motorSpeed : count_speed += 5);
  }

  if (joystickYValue > 900) {
    MotorTurnRight(count_speed >= motorSpeed ? count_speed = motorSpeed : count_speed += 5);
  } 
  else if (joystickYValue < 100) {
    MotorTurnLeft(count_speed >= motorSpeed ? count_speed = motorSpeed : count_speed += 5);
  }

  if ((joystickXValue > 400 && joystickXValue < 600) &&
      (joystickYValue > 400 && joystickYValue < 600)) {
    MotorStop();
  }
}

/* ================= AUTO MODE ================= */

void Mode_Auto() {

  if (joystickXValue > 900) {
    autoForward = true;
    autoReverse = false;
    count_speed = 0;
  } 
  else if (joystickXValue < 100) {
    autoForward = false;
    autoReverse = true;
    count_speed = 0;
  }

  if (autoForward) {

    if (accel_roll > 5) {
      MotorTurnRight(count_speed >= motorSpeed ? count_speed = motorSpeed : count_speed += 5);
    } 
    else if (accel_roll < -5) {
      MotorTurnLeft(count_speed >= motorSpeed ? count_speed = motorSpeed : count_speed += 5);
    } 
    else {
      MotorForward(count_speed >= motorSpeed ? count_speed = motorSpeed : count_speed += 5);
    }
  }

  if (autoReverse) {
    MotorReverse(count_speed >= motorSpeed ? count_speed = motorSpeed : count_speed += 5);
  }
}

/* ================= ACCEL DATA ================= */

void AccelData() {

  Vector norm = accelerometer.readNormalize();
  Vector filtered = accelerometer.lowPassFilter(norm, 0.5);

  accel_pitch = -(atan2(filtered.XAxis,
                sqrt(filtered.YAxis * filtered.YAxis +
                     filtered.ZAxis * filtered.ZAxis)) * 180.0) / M_PI;

  accel_roll = (atan2(filtered.YAxis, filtered.ZAxis) * 180.0) / M_PI;
}

/* ================= MOTOR CONTROL ================= */

void MotorForward(int speed) {

  // 🔥 HANYA BLOCK MAJU
  if (!remoteEnabled) {
    MotorStop();
    return;
  }

  digitalWrite(motorLeftIN1, HIGH);
  digitalWrite(motorLeftIN2, LOW);
  analogWrite(motorLeftPWM, speed);

  digitalWrite(motorRightIN1, HIGH);
  digitalWrite(motorRightIN2, LOW);
  analogWrite(motorRightPWM, speed);
}

void MotorReverse(int speed) {
  digitalWrite(motorLeftIN1, LOW);
  digitalWrite(motorLeftIN2, HIGH);
  analogWrite(motorLeftPWM, speed);

  digitalWrite(motorRightIN1, LOW);
  digitalWrite(motorRightIN2, HIGH);
  analogWrite(motorRightPWM, speed);
}

void MotorTurnLeft(int speed) {
  digitalWrite(motorLeftIN1, LOW);
  digitalWrite(motorLeftIN2, HIGH);
  analogWrite(motorLeftPWM, speed);

  digitalWrite(motorRightIN1, HIGH);
  digitalWrite(motorRightIN2, LOW);
  analogWrite(motorRightPWM, speed);
}

void MotorTurnRight(int speed) {
  digitalWrite(motorLeftIN1, HIGH);
  digitalWrite(motorLeftIN2, LOW);
  analogWrite(motorLeftPWM, speed);

  digitalWrite(motorRightIN1, LOW);
  digitalWrite(motorRightIN2, HIGH);
  analogWrite(motorRightPWM, speed);
}

void MotorStop() {

  count_speed = 0;

  digitalWrite(motorLeftIN1, LOW);
  digitalWrite(motorLeftIN2, LOW);
  analogWrite(motorLeftPWM, 0);

  digitalWrite(motorRightIN1, LOW);
  digitalWrite(motorRightIN2, LOW);
  analogWrite(motorRightPWM, 0);
}