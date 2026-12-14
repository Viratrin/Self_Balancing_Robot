// motors.h - the TB6612FNG motor driver: pin setup, driving, stopping, and turning the
// controller's demand into a PWM command for each motor.
#pragma once
#include "config.h"

extern bool driving;   // true while the driver is enabled and the motors are being driven

void motorsBegin();                                          // pin setup, motors off
void stopMotors();                                           // driver off (STBY LOW), wheels coast
void driveMotors(int pwmRight, int pwmLeft);                 // -255..255 per motor; off if D7 is open
int motorCommand(float demand, int startPos, int startNeg);  // demand -> PWM for one motor
void haltWithMessage(const __FlashStringHelper *message);    // motors off, print, stop forever
