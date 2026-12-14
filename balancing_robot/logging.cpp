// logging.cpp - see logging.h.
#include "logging.h"
#include "balance.h"   // angle, targetAngle, speedEst, posM, speedSet, turnSet
#include "motors.h"    // driving
#include "remote.h"    // remoteBad
#include "imu.h"       // angleOffset, gyroBias

unsigned long peakLoopUs = 0;
static uint8_t satCount = 0; // control updates at +/-MAX_PWM in the current report window
static uint16_t errCount = 0;      // IMU read failures + late control updates, since reset
#if LOG_MODE == 1
static uint16_t skippedLines = 0;  // CSV lines skipped because the serial buffer was full
static uint8_t logTick = 0;
#else
static unsigned long lastLogMs = 0;
#endif

void countError() {
  if (errCount < 65535) ++errCount;
}

void countSaturation(int pwmR, int pwmL) {
  if (driving && (abs(pwmR) == MAX_PWM || abs(pwmL) == MAX_PWM) && satCount < 255) ++satCount;
}

void printConfig() {
  // Settings line, so every saved log records what it was run with.
  Serial.print(F("cfg:KP=")); Serial.print(KP);
  Serial.print(F(",KD=")); Serial.print(KD);
  Serial.print(F(",KV=")); Serial.print(KV);
  Serial.print(F(",KX=")); Serial.print(KX);
  Serial.print(F(",tickmm=")); Serial.print(M_PER_TICK * 1000.0f, 1);
  Serial.print(F(",trim=")); Serial.print(BALANCE_TRIM_DEG);
  Serial.print(F(",startR=")); Serial.print(RIGHT_START_POS);
  Serial.print(F(",startL=")); Serial.print(LEFT_START_POS);
  Serial.print(F(",maxPWM=")); Serial.print(MAX_PWM);
  Serial.print(F(",remote=")); Serial.print(REMOTE);
  // acc0 = accelerometer angle that counts as 0 deg (deg, absolute): BALANCE_ANGLE_DEG, or the
  // calibration pose if USE_FIXED_BALANCE_ANGLE is 0. Every logged deg is relative to it, so
  // acc0 + average deg while balancing in place = the robot's true balance angle.
  // gyro0 = measured gyro bias (deg/s).
  Serial.print(F(",acc0=")); Serial.print(angleOffset, 3);
  Serial.print(F(",gyro0=")); Serial.println(gyroBias, 3);
#if LOG_MODE == 1
  // spd_x100 = wheel speed in cm/s, pos_cm = distance from home in cm,
  // cmd_x100 = commanded speed in cm/s, turn = commanded PWM difference (remote control)
  Serial.print(F("csv:t_ms,d7,deg_x10,dps_x10,demand,pwmR,pwmL,tgt_x10,spd_x100,pos_cm,cmd_x100,turn,sat,err,skip,hz="));
  Serial.println(1000000UL / (LOOP_US * LOG_EVERY));
#endif
}

void logUpdate(bool armed, float rate, float demand, int pwmR, int pwmL) {
#if LOG_MODE == 1
  if (++logTick >= LOG_EVERY) {
    logTick = 0;
    if (Serial.availableForWrite() >= 63) {   // buffer empty: a typical line (~55 bytes) never waits
      Serial.print(millis());
      Serial.print(','); Serial.print(armed ? 0 : 1);
      Serial.print(','); Serial.print((int)lroundf(angle * 10));
      Serial.print(','); Serial.print((int)lroundf(rate * 10));
      Serial.print(','); Serial.print((int)lroundf(demand));
      Serial.print(','); Serial.print(driving ? pwmR : 0);
      Serial.print(','); Serial.print(driving ? pwmL : 0);
      Serial.print(','); Serial.print((int)lroundf(targetAngle * 10));
      Serial.print(','); Serial.print((int)lroundf(speedEst * 100));
      Serial.print(','); Serial.print((int)lroundf(posM * 100));
      Serial.print(','); Serial.print((int)lroundf(speedSet * 100));
      Serial.print(','); Serial.print((int)lroundf(turnSet));
      Serial.print(','); Serial.print(satCount);
      Serial.print(','); Serial.print(errCount);
      Serial.print(','); Serial.println(skippedLines);
      satCount = 0;
    } else if (skippedLines < 65535) {
      ++skippedLines;
    }
  }
#else
  (void)armed; (void)demand;   // only the CSV line uses these
  unsigned long ms = millis();
  if (ms - lastLogMs >= 200 && Serial.availableForWrite() >= 62) {
    lastLogMs = ms;
    Serial.print(F("D7=")); Serial.print(digitalRead(ARM_PIN));
    Serial.print(F(" deg=")); Serial.print(angle, 1);
    Serial.print(F(" dps=")); Serial.print(rate, 1);
    Serial.print(F(" pwmR=")); Serial.print(driving ? pwmR : 0);
    Serial.print(F(" pwmL=")); Serial.print(driving ? pwmL : 0);
    Serial.print(F(" peak_us=")); Serial.print(peakLoopUs);
    Serial.print(F(" sat=")); Serial.print(satCount);
    Serial.print(F(" tgt=")); Serial.print(targetAngle, 1);
    Serial.print(F(" spd=")); Serial.print(speedEst, 2);   // m/s
    Serial.print(F(" pos=")); Serial.print(posM, 2);       // m from home
    Serial.print(F(" cmd=")); Serial.print(speedSet, 2);   // commanded speed, m/s
    Serial.print(F(" turn=")); Serial.print(turnSet, 0);   // commanded PWM difference
    Serial.print(F(" bad=")); Serial.print(remoteBad);     // rejected remote messages
    Serial.print(F(" err=")); Serial.println(errCount);
    peakLoopUs = 0;
    satCount = 0;
  }
#endif
}
