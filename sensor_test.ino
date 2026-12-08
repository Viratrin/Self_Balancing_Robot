#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_I2CDevice.h>
#include <math.h>

const uint8_t ARM_PIN = 7, STBY = 6;
const uint8_t AIN1 = 13, AIN2 = 12, PWMA = 11;
const uint8_t BIN1 = 8, BIN2 = 9, PWMB = 10;
const int RIGHT_SIGN = 1, LEFT_SIGN = 1;

const float KP = 70.0f;  // PWM units per degree
const float KI = 0.0f;       // PWM per degree-second. Was 15; the speed loop's KVI now does this job
const float KD = 1.0f;   // PWM units per degree/second
const float I_LIMIT = 50.0f; // most PWM the integral term may ever contribute
// Start-up PWM added separately for each motor, ramped in over the first 8 demand units.
// RIGHT_* = driver channel A (pins 13/12/11), LEFT_* = channel B (pins 8/9/10).
// The channel-A gearmotor is the stiff one: it needs about twice the PWM to start
// (measured in the air: ~62 vs ~30), so channel A gets the bigger boost.
// POS = the direction a positive command drives (catching a positive lean),
// NEG = the other way. Change only these to retune.
const int RIGHT_START_POS = 60, RIGHT_START_NEG = 60;   // channel A, stiff motor
const int LEFT_START_POS  = 30, LEFT_START_NEG  = 30;   // channel B
const int MAX_START = max(max(RIGHT_START_POS, RIGHT_START_NEG), max(LEFT_START_POS, LEFT_START_NEG));
const int MAX_PWM = 255;  // output limit on the 0-255 scale (was 200: more speed headroom)
const unsigned long LOOP_US = 5000; // 200 Hz
const float FILTER_TAU_S = 0.49f;   // same accel/gyro blend as 0.98 at 100 Hz

// ---- Speed loop (stops drift) ----
// With no encoders, rolling speed is estimated from the drive the controller has been
// applying (a DC motor's speed follows its drive above the start threshold), smoothed.
// speed = -1..1, where 1 = the most drive available before the output pins.
// The loop leans the robot against its own rolling to brake it:
//   targetAngle = -(KV * speed + KVI * integral of speed)
// and the PD then holds that lean instead of 0. The integral also finds the true
// balance angle by itself, which removes the calibration offset behind the drift.
// KV = 0 and KVI = 0 switch it off. Keep KP * KV below DRIVE_RANGE (195 now).
// BALANCE_TRIM_DEG: the lean (relative to the calibration pose) at which the robot really
// balances. The speed loop starts from here instead of 0, so it doesn't have to find it
// while already rolling away. To measure: get a good run (pat it going if needed) and
// read the steady tgt= value in the log; put that number here. 0 = old behaviour.
const float BALANCE_TRIM_DEG = 0.0f;
const float KV  = 1.0f;              // degrees of lean per unit speed
const float KVI = 0.5f;              // degrees of lean per (unit speed x second)
const float TARGET_LIMIT_DEG = 2.0f; // the speed loop never moves the target more than this from the trim
const float SPEED_TAU_S = 0.15f;     // how quickly the speed estimate follows the drive
const float DRIVE_RANGE = MAX_PWM - MAX_START; // demand at which the stiffer motor pins

// ---- Logging (none of this changes the control) ----
// LOG_MODE 0: the readable line every 200 ms, as before.
// LOG_MODE 1: compact CSV, one line every LOG_EVERY control updates (4 = 50 Hz, 2 = 100 Hz).
//             Integers, scaled (deg_x10 = degrees x 10). Column names are in the "csv:"
//             line printed at startup. Lines that would stall the loop are skipped and counted.
// err = running count of IMU read failures plus control updates that ran late (> 7.5 ms).
#define LOG_MODE 1
const uint8_t LOG_EVERY = 4;
// Crash recorder: keeps the last CRASH_SAMPLES samples (one every CRASH_EVERY control
// updates) in RAM. When |deg| passes CRASH_DEG with D7 grounded, it stops the motors,
// prints the buffer once (lines start with "c,"), then carries on as normal. It re-arms
// once |deg| is back under REARM_DEG (robot picked back up).
#define CRASH_RECORDER 1
const uint8_t CRASH_EVERY = 2;       // 2 = 100 Hz
const uint8_t CRASH_SAMPLES = 100;   // 100 samples x 10 ms = the last 1.0 s
const float CRASH_DEG = 30.0f;
const float REARM_DEG = 10.0f;

Adafruit_MPU6050 mpu;
Adafruit_I2CDevice imuBus(0x68, &Wire);
float gyroBias = 0, angleOffset = 0, angle = 0;
float integralPwm = 0; // integral term, already multiplied by KI (PWM units)
float speedEst = 0, speedIntegral = 0, targetAngle = BALANCE_TRIM_DEG, lastDemand = 0; // speed loop
unsigned long lastLoopUs = 0, lastLogMs = 0, peakLoopUs = 0;
uint8_t satCount = 0; // control updates at +/-MAX_PWM in the current report window
bool needsAngleSeed = true;
bool driving = false;
uint16_t errCount = 0;      // IMU read failures + late control updates, since reset
uint16_t skippedLines = 0;  // CSV lines skipped because the serial buffer was full
uint8_t logTick = 0;

#if CRASH_RECORDER
struct CrashSample { int16_t deg10, dps10, demand; int8_t tgt10, spd100; };  // 8 bytes
CrashSample crashBuf[CRASH_SAMPLES];
uint8_t crashHead = 0, crashCount = 0, crashTick = 0;
bool crashArmed = true;
const int16_t GLITCH_MARK = -32768;  // a sample with this angle marks an IMU failure

int16_t to16(float v) { return (int16_t)constrain(lroundf(v), -32767L, 32767L); }
int8_t to8(float v) { return (int8_t)constrain(lroundf(v), -127L, 127L); }

void crashPush(int16_t deg10, int16_t dps10, int16_t demand, int8_t tgt10, int8_t spd100) {
  crashBuf[crashHead] = {deg10, dps10, demand, tgt10, spd100};
  crashHead = (crashHead + 1) % CRASH_SAMPLES;
  if (crashCount < CRASH_SAMPLES) ++crashCount;
}

// Prints oldest to newest. i = 0 is the moment it tripped; i = -50 is 50 samples earlier.
void crashDump() {
  Serial.print(F("crash_begin,samples=")); Serial.print(crashCount);
  Serial.print(F(",ms_per_sample=")); Serial.println(CRASH_EVERY * LOOP_US / 1000);
  Serial.println(F("c,i,deg_x10,dps_x10,demand,tgt_x10,spd_x100"));
  uint8_t start = (crashHead + CRASH_SAMPLES - crashCount) % CRASH_SAMPLES;
  for (uint8_t k = 0; k < crashCount; ++k) {
    const CrashSample &s = crashBuf[(start + k) % CRASH_SAMPLES];
    Serial.print(F("c,")); Serial.print((int)k - (int)crashCount + 1);
    if (s.deg10 == GLITCH_MARK) { Serial.println(F(",GLITCH")); continue; }
    Serial.print(','); Serial.print(s.deg10);
    Serial.print(','); Serial.print(s.dps10);
    Serial.print(','); Serial.print(s.demand);
    Serial.print(','); Serial.print(s.tgt10);
    Serial.print(','); Serial.println(s.spd100);
  }
  Serial.println(F("crash_end"));
  crashHead = crashCount = 0;
}
#endif

void stopMotors() {
  digitalWrite(STBY, LOW);
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
  driving = false;
}

void driveOneMotor(uint8_t in1, uint8_t in2, uint8_t pwmPin, int command) {
  digitalWrite(in1, command > 0 ? HIGH : LOW);
  digitalWrite(in2, command < 0 ? HIGH : LOW);
  analogWrite(pwmPin, abs(command));
}

void driveMotors(int pwmRight, int pwmLeft) {
  if ((pwmRight == 0 && pwmLeft == 0) || digitalRead(ARM_PIN) == HIGH) {
    stopMotors();
    return;
  }
  driveOneMotor(AIN1, AIN2, PWMA, pwmRight * RIGHT_SIGN);
  driveOneMotor(BIN1, BIN2, PWMB, pwmLeft * LEFT_SIGN);
  digitalWrite(STBY, HIGH);
  driving = true;
}

int16_t signedWord(const uint8_t *p) {
  return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

bool readTilt(float &accelAngle, float &rate, bool &accelOK) {
  // One checked burst from ACCEL_XOUT_H through GYRO_ZOUT_L.
  uint8_t reg = 0x3B, data[14];
  if (!imuBus.write_then_read(&reg, 1, data, sizeof(data))) return false;

  float x = signedWord(data) / 16384.0f;     // g at +/-2 g
  float y = signedWord(data + 2) / 16384.0f;
  float z = signedWord(data + 4) / 16384.0f;
  rate = signedWord(data + 10) / 65.5f;      // deg/s at +/-500 deg/s
  accelAngle = atan2f(-x, z) * RAD_TO_DEG;

  float norm2 = x*x + y*y + z*z;
  accelOK = norm2 >= 0.75f*0.75f && norm2 <= 1.25f*1.25f;
  return true;
}

void haltWithMessage(const __FlashStringHelper *message) {
  stopMotors();
  Serial.println(message);
  while (true) delay(100);
}

void setup() {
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

  Serial.begin(115200);
  Wire.begin();
  Wire.setWireTimeout(3000, true);
  if (!mpu.begin() || !imuBus.begin()) haltWithMessage(F("MPU6050 missing"));
  Wire.setClock(400000);
  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);
  mpu.setSampleRateDivisor(0); // sensor updates faster than the controller

  Serial.println(F("Hold upright and still for calibration"));
  delay(100);
  for (int i = 0; i < 400; ++i) {
    float tilt, rate;
    bool accelOK;
    if (!readTilt(tilt, rate, accelOK) || !accelOK)
      haltWithMessage(F("Calibration failed; hold upright and reset"));
    angleOffset += tilt;
    gyroBias += rate;
    delay(5);
  }
  angleOffset /= 400;
  gyroBias /= 400;
  Serial.println(F("Ready. D7 to GND enables motors"));
  // Settings line, so every saved log records what it was run with.
  Serial.print(F("cfg:KP=")); Serial.print(KP);
  Serial.print(F(",KD=")); Serial.print(KD);
  Serial.print(F(",KI=")); Serial.print(KI);
  Serial.print(F(",KV=")); Serial.print(KV);
  Serial.print(F(",KVI=")); Serial.print(KVI);
  Serial.print(F(",trim=")); Serial.print(BALANCE_TRIM_DEG);
  Serial.print(F(",startR=")); Serial.print(RIGHT_START_POS);
  Serial.print(F(",startL=")); Serial.print(LEFT_START_POS);
  Serial.print(F(",maxPWM=")); Serial.println(MAX_PWM);
#if LOG_MODE == 1
  Serial.print(F("csv:t_ms,d7,deg_x10,dps_x10,demand,pwmR,pwmL,tgt_x10,spd_x100,sat,err,skip,hz="));
  Serial.println(1000000UL / (LOOP_US * LOG_EVERY));
#endif
  lastLoopUs = micros();
}

// demand -> PWM for one motor, using that motor's start PWM for the commanded direction.
int motorCommand(float demand, int startPos, int startNeg) {
  float magnitude = fabsf(demand);
  if (magnitude <= 1.0f) return 0;
  int start = demand > 0 ? startPos : startNeg;
  float boostFraction = fminf((magnitude - 1.0f) / 8.0f, 1.0f);
  int pwm = (int)lroundf(fminf(magnitude + start * boostFraction, MAX_PWM));
  return demand < 0 ? -pwm : pwm;
}

void loop() {
  if (driving && digitalRead(ARM_PIN) == HIGH) stopMotors();

  unsigned long now = micros();
  unsigned long elapsed = now - lastLoopUs;
  if (elapsed < LOOP_US) return;
  lastLoopUs = now;
  peakLoopUs = max(peakLoopUs, elapsed);
  if (elapsed > LOOP_US * 3 / 2 && errCount < 65535) ++errCount;  // ran late

  float tilt, rate;
  bool accelOK;
  if (elapsed > 50000UL || !readTilt(tilt, rate, accelOK)) {
    if (errCount < 65535) ++errCount;
#if CRASH_RECORDER
    crashPush(GLITCH_MARK, 0, 0, 0, 0);
#endif
    stopMotors();
    needsAngleSeed = true;
    integralPwm = 0;
    speedEst = speedIntegral = 0;
    targetAngle = BALANCE_TRIM_DEG;
    return;
  }

  tilt -= angleOffset;
  rate -= gyroBias;
  float dt = elapsed * 1e-6f;
  if (needsAngleSeed) {
    if (!accelOK) return; // motors already off until a valid tilt is available
    angle = tilt;
    needsAngleSeed = false;
  } else {
    angle += rate * dt;
    if (accelOK) angle += (dt / (FILTER_TAU_S + dt)) * (tilt - angle);
  }

  bool armed = digitalRead(ARM_PIN) == LOW;

  // Speed loop: everything resets while D7 is open, so enabling starts from the trim.
  if (!armed) {
    speedEst = speedIntegral = 0;
    targetAngle = BALANCE_TRIM_DEG;
  } else {
    float drive = driving ? constrain(lastDemand, -DRIVE_RANGE, DRIVE_RANGE) / DRIVE_RANGE : 0.0f;
    speedEst += (dt / (SPEED_TAU_S + dt)) * (drive - speedEst);
    if (KVI > 0) {
      float maxIntegral = TARGET_LIMIT_DEG / KVI;
      speedIntegral = constrain(speedIntegral + speedEst * dt, -maxIntegral, maxIntegral);
    }
    targetAngle = BALANCE_TRIM_DEG + constrain(-(KV * speedEst + KVI * speedIntegral),
                                               -TARGET_LIMIT_DEG, TARGET_LIMIT_DEG);
  }

  // PD now holds targetAngle instead of 0.
  // Integral: cleared while D7 is open, frozen while the output is pinned, clamped.
  float error = angle - targetAngle;
  float pd = KP * error + KD * rate;
  if (!armed) {
    integralPwm = 0;
  } else if (fabsf(pd + integralPwm) < MAX_PWM - MAX_START) {  // freeze once either motor is pinned
    integralPwm = constrain(integralPwm + KI * error * dt, -I_LIMIT, I_LIMIT);
  }

  // Keep estimating tilt even when D7 is open. Recheck D7 at the driver.
  float demand = pd + integralPwm;
  lastDemand = demand;
  int pwmR = motorCommand(demand, RIGHT_START_POS, RIGHT_START_NEG);
  int pwmL = motorCommand(demand, LEFT_START_POS, LEFT_START_NEG);
  driveMotors(pwmR, pwmL);
  if (driving && (abs(pwmR) == MAX_PWM || abs(pwmL) == MAX_PWM) && satCount < 255) ++satCount;

#if CRASH_RECORDER
  if (++crashTick >= CRASH_EVERY) {
    crashTick = 0;
    crashPush(to16(angle * 10), to16(rate * 10), to16(demand),
              to8(targetAngle * 10), to8(speedEst * 100));
  }
  if (fabsf(angle) < REARM_DEG) crashArmed = true;
  if (crashArmed && armed && fabsf(angle) > CRASH_DEG) {
    stopMotors();            // it has fallen; stop while printing (takes ~0.3 s)
    crashDump();
    crashArmed = false;
    lastLoopUs = micros();   // don't count the printing time as a stalled loop
    return;
  }
#endif

#if LOG_MODE == 1
  if (++logTick >= LOG_EVERY) {
    logTick = 0;
    if (Serial.availableForWrite() >= 60) {
      Serial.print(millis());
      Serial.print(','); Serial.print(armed ? 0 : 1);
      Serial.print(','); Serial.print((int)lroundf(angle * 10));
      Serial.print(','); Serial.print((int)lroundf(rate * 10));
      Serial.print(','); Serial.print((int)lroundf(demand));
      Serial.print(','); Serial.print(driving ? pwmR : 0);
      Serial.print(','); Serial.print(driving ? pwmL : 0);
      Serial.print(','); Serial.print((int)lroundf(targetAngle * 10));
      Serial.print(','); Serial.print((int)lroundf(speedEst * 100));
      Serial.print(','); Serial.print(satCount);
      Serial.print(','); Serial.print(errCount);
      Serial.print(','); Serial.println(skippedLines);
      satCount = 0;
    } else if (skippedLines < 65535) {
      ++skippedLines;
    }
  }
#else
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
    Serial.print(F(" spd=")); Serial.print(speedEst, 2);
    Serial.print(F(" err=")); Serial.println(errCount);
    peakLoopUs = 0;
    satCount = 0;
  }
#endif
}