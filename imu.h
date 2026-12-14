// imu.h - the MPU-6050: setup, startup calibration, and reading tilt and rotation rate.
#pragma once
#include "config.h"

extern float gyroBias;      // gyro reading at rest (deg/s), measured during calibration

void imuBegin();       // I2C and sensor setup; halts with "MPU6050 missing" if not found
void calibrateImu();   // measures gyroBias from 400 readings while the robot is still (any pose)
bool readTilt(float &accelAngle, float &rate, bool &accelOK);  // false if the I2C read failed
