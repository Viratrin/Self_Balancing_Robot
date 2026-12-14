// imu.h - the MPU-6050: setup, startup calibration, and reading tilt and rotation rate.
#pragma once
#include "config.h"

extern float gyroBias;      // gyro reading at rest (deg/s), measured during calibration
extern float angleOffset;   // accelerometer angle that counts as 0 deg: BALANCE_ANGLE_DEG, or
                            // the calibration pose if USE_FIXED_BALANCE_ANGLE is 0

void imuBegin();       // I2C and sensor setup; halts with "MPU6050 missing" if not found
void calibrateImu();   // averages 400 readings while the robot is held still
bool readTilt(float &accelAngle, float &rate, bool &accelOK);  // false if the I2C read failed
