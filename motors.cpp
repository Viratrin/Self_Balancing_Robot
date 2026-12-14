// motors.cpp - see motors.h.
#include "motors.h"
#include "encoders.h"   // driveMotors() records each motor's direction for the encoder ticks

bool driving = false;

void motorsBegin() {
  pinMode(ARM_PIN, INPUT_PULLUP);
  digitalWrite(STBY, LOW);
  pinMode(STBY, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  stopMotors();
}

void stopMotors() {
  digitalWrite(STBY, LOW);
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
  driving = false;
}

static void driveOneMotor(uint8_t in1, uint8_t in2, uint8_t pwmPin, int command) {
  digitalWrite(in1, command > 0 ? HIGH : LOW);
  digitalWrite(in2, command < 0 ? HIGH : LOW);
  analogWrite(pwmPin, abs(command));
}

void driveMotors(int pwmRight, int pwmLeft) {
  if ((pwmRight == 0 && pwmLeft == 0) || digitalRead(ARM_PIN) == HIGH) {
    stopMotors();
    return;
  }
  // Remember each motor's direction for the encoder ticks. A motor at 0 keeps its last
  // direction, because a coasting wheel keeps turning the way it was driven.
  if (pwmRight != 0) dirA = pwmRight > 0 ? 1 : -1;
  if (pwmLeft != 0) dirB = pwmLeft > 0 ? 1 : -1;
  driveOneMotor(AIN1, AIN2, PWMA, pwmRight * RIGHT_SIGN);
  driveOneMotor(BIN1, BIN2, PWMB, pwmLeft * LEFT_SIGN);
  digitalWrite(STBY, HIGH);
  driving = true;
}

// demand -> PWM for one motor, using that motor's start PWM for the commanded direction.
int motorCommand(float demand, int startPos, int startNeg) {
  float magnitude = fabsf(demand);
  if (magnitude <= 1.0f) return 0;
  int start = demand > 0 ? startPos : startNeg;
  // How much of the start boost to add: 0 at demand 1, rising evenly to 1 (full boost) at demand 9.
  // Ramping it in avoids a jump from 0 to +/-start PWM that would make the wheels chatter near upright.
  float boostFraction = fminf((magnitude - 1.0f) / 8.0f, 1.0f);
  // PWM = demand + this motor's start boost, capped at MAX_PWM and rounded to a whole number.
  int pwm =(int)lroundf(fminf(magnitude + start * boostFraction, MAX_PWM));
  return demand < 0 ? -pwm : pwm;
}

void haltWithMessage(const __FlashStringHelper *message) {
  stopMotors();
  Serial.println(message);
  while (true) delay(100);
}
