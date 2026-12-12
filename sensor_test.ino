#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_I2CDevice.h>
#include <math.h>

const uint8_t ARM_PIN = 7, STBY = 6;
const uint8_t AIN1 = 13, AIN2 = 12, PWMA = 11;
const uint8_t BIN1 = 8, BIN2 = 9, PWMB = 10;
const int RIGHT_SIGN = 1, LEFT_SIGN = 1;

const float KP = 70.0f;  // PWM units per degree
const float KD = 1.0f;   // PWM units per degree/second

const float I_LIMIT = 50.0f; // most PWM the integral term may ever contribute


// Start-up PWM added separately for each motor, ramped in over the first 8 demand units.
// RIGHT_* = driver channel A (pins 13/12/11), LEFT_* = channel B (pins 8/9/10).
// The channel-A gearmotor is the stiff one: it needs about twice the PWM to start
// (measured in the air: ~62 vs ~30), so channel A gets the bigger boost.
// POS = the direction a positive command drives (catching a positive lean),
// NEG = the other way. Change only these to retune.

// We have two because the motor might be stiffer in one direction than the other, not tested yet.
const int RIGHT_START_POS = 60, RIGHT_START_NEG = 60;   // channel A, stiff motor
const int LEFT_START_POS  = 30, LEFT_START_NEG  = 30;   // channel B
const int MAX_START = max(max(RIGHT_START_POS, RIGHT_START_NEG), max(LEFT_START_POS, LEFT_START_NEG));
const int MAX_PWM = 255;  // output limit on the 0-255 scale (was 200: more speed headroom)

const unsigned long LOOP_US = 5000; // 200 Hz
// One update every 5 ms (LOOP_US = 5000). One update takes the Uno about 1.5 ms: 
// reading the IMU over I2C at 400 kHz, doing the floating-point math, and setting the motor PWM. 
// That leaves plenty of spare time. err stayed at 0 in our logs, so the loop kept up. 
// PWM keeps running between updates and the gearmotors react over tens of milliseconds. 
// Updating often makes the controller notice tilt sooner. A robot this size falls over in about a tenth of a second, 
// which calls for roughly 100–200 Hz. Going slower would add delay that weakens the KD term. 
// Going faster would also barely help, because the IMU's 44 Hz filter (about 5 ms of delay).


const float FILTER_TAU_S = 0.49f;   // same accel/gyro blend as 0.98 at 100 Hz
// The robot estimates its tilt from two sensors with complementary weaknesses. 
// The gyro measures how fast the robot is rotating and adding them up to get an angle slowly drifts. 
// The accelerometer finds the true angle from the direction of gravity, so it doesn't drift, but it is noisy and it mistakes any acceleration of the robot for tilt. 
// A complementary filter combines them. On each update the code first moves the angle by the gyro rate times time. 
// It then moves the angle 1% of the way toward the accelerometer's reading, a fraction set by dt / (FILTER_TAU_S + dt). 
// FILTER_TAU_S is a time constant in seconds. 
// The value 0.49 s comes from the common hobby setting of 98% gyro / 2% accelerometer at 100 Hz (τ = 0.98 × 0.01 / 0.02). 

// ---- Speed loop (wheel encoders) ----
// The encoders measure how fast the wheels turn and how far the robot has rolled since
// balancing started ("home"). The loop leans the robot against its rolling to brake it,
// and against its distance from home to bring it back:
//   targetAngle = trim - (KV * speed + KX * position)
// The PD controller then balances the robot at targetAngle.
// Speed is in m/s, position in m; positive = the direction a positive demand drives.
// Starting values: KV 5 asks for 2 deg of braking lean at 0.4 m/s; KX 3 asks for 1 deg of
// lean back toward home at 0.33 m away.

// BALANCE_TRIM_DEG: the lean (relative to the calibration pose) at which the robot really balances.
const float BALANCE_TRIM_DEG = 0.0f;
const float KV = 5.0f;               // degrees of lean per m/s of rolling speed
const float KX = 3.0f;               // degrees of lean per m away from home
const float TARGET_LIMIT_DEG = 4.0f; // the speed loop never moves the target more than this from the trim
const float SPEED_TAU_S = 0.1f;      // smoothing of the measured speed (seconds)

// ---- Wheel encoders ----
// One magnet ring + Hall sensor per wheel. Every pole change is one tick; 8 per wheel turn.
// The sensors can't tell direction, so each tick takes the direction its motor was last driven.
const uint8_t ENC_A = 2, ENC_B = 3;    // motor A (driver A01/A02) -> D2, motor B (B01/B02) -> D3
const float TICKS_PER_REV = 8.0f;      // measured: 10 wheel turns = 80-82 ticks
const float WHEEL_DIAMETER_M = 0.065f;
const float M_PER_TICK = PI * WHEEL_DIAMETER_M / TICKS_PER_REV;  // ~0.0255 m of travel per tick
const unsigned long MIN_TICK_US = 2000;        // ticks closer than this are noise (full speed is ~40 ms apart)
const unsigned long SPEED_TIMEOUT_US = 400000; // no tick for 0.4 s: that wheel counts as stopped

// ---- Logging  ----
// LOG_MODE 0: readable line every 200 ms.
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
float speedEst = 0, posM = 0, targetAngle = BALANCE_TRIM_DEG; // speed loop: m/s, m from home, deg
long homeTicks = 0;  // encoder position (ticks A + B) where the current balancing run started
unsigned long lastLoopUs = 0, lastLogMs = 0, peakLoopUs = 0;
uint8_t satCount = 0; // control updates at +/-MAX_PWM in the current report window
bool needsAngleSeed = true;
bool driving = false;
uint16_t errCount = 0;      // IMU read failures + late control updates, since reset
uint16_t skippedLines = 0;  // CSV lines skipped because the serial buffer was full
uint8_t logTick = 0;

// ---- Encoder counting (runs in interrupts) ----
// The interrupt functions run instantly on every change of an encoder signal, even in the
// middle of other code, so no tick is missed. volatile = can change at any moment.
volatile long ticksA = 0, ticksB = 0;                     // position in ticks, signed
volatile unsigned long lastTickUsA = 0, lastTickUsB = 0;  // when the last tick arrived (micros)
volatile unsigned long periodUsA = 0, periodUsB = 0;      // time between the last two ticks
volatile int8_t dirA = 1, dirB = 1;          // direction each motor was last driven (set in driveMotors)
volatile int8_t tickDirA = 1, tickDirB = 1;  // direction given to the last counted tick

void onTickA() {
  unsigned long now = micros();
  if (now - lastTickUsA < MIN_TICK_US) return;   // impossibly soon after the last tick: noise
  periodUsA = now - lastTickUsA;
  lastTickUsA = now;
  ticksA += dirA;
  tickDirA = dirA;
}

void onTickB() {
  unsigned long now = micros();
  if (now - lastTickUsB < MIN_TICK_US) return;
  periodUsB = now - lastTickUsB;
  lastTickUsB = now;
  ticksB += dirB;
  tickDirB = dirB;
}

// Speed of one wheel in m/s: one tick of travel divided by the time between ticks.
// If the next tick is already later than the last gap, the wheel must be slowing, so the time
// since the last tick is used instead. No tick for SPEED_TIMEOUT_US: stopped.
float wheelSpeed(unsigned long periodUs, unsigned long sinceUs, int8_t dir) {
  if (periodUs == 0 || sinceUs > SPEED_TIMEOUT_US) return 0.0f;
  unsigned long t = max(periodUs, sinceUs);
  return dir * (M_PER_TICK * 1e6f) / t;
}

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

    // F() stores a fixed text message in the Arduino's flash memory instead of in its RAM. 
    // The Uno has 32 KB of flash for the program but only 2 KB of RAM for variables. 
    // Normally every quoted string in the sketch is copied into RAM at startup and stays there. 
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
  // Remember each motor's direction for the encoder ticks. A motor at 0 keeps its last
  // direction, because a coasting wheel keeps turning the way it was driven.
  if (pwmRight != 0) dirA = pwmRight > 0 ? 1 : -1;
  if (pwmLeft != 0) dirB = pwmLeft > 0 ? 1 : -1;
  driveOneMotor(AIN1, AIN2, PWMA, pwmRight * RIGHT_SIGN);
  driveOneMotor(BIN1, BIN2, PWMB, pwmLeft * LEFT_SIGN);
  digitalWrite(STBY, HIGH);
  driving = true;
}

// Joins two bytes from the IMU into one signed 16-bit reading.
// The MPU-6050 sends each measurement as 2 bytes, high byte first (p[0]) then low byte (p[1]).
// The high byte is widened to 16 bits and shifted into the top half (<< 8), then the low byte
// is OR-ed into the bottom half: 0x12, 0x34 -> 0x1234. The final (int16_t) reads the result
// as signed (two's complement), so negative readings come out negative: 0xFF, 0x38 -> -200.
// The (uint16_t) cast before the shift keeps 0xFF << 8 from overflowing a signed int.
int16_t signedWord(const uint8_t *p) {
  return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

bool readTilt(float &accelAngle, float &rate, bool &accelOK) {
  // x3B is the address of the IMU accelerometer
  uint8_t reg = 0x3B, data[14];

  //Bytes	0–1	2–3	4–5	6–7	8–9	10–11	12–13
	//accelX	accelY	accelZ temperature	gyroX	gyroY	gyroZ

  if (!imuBus.write_then_read(&reg, 1, data, sizeof(data))) return false;

  float x = signedWord(data) / 16384.0f;     // g at +/-2 g
  float y = signedWord(data + 2) / 16384.0f;
  float z = signedWord(data + 4) / 16384.0f;
  rate = signedWord(data + 10) / 65.5f;      // the gyro is set to ±500 °/s, so 32768 / 500 ≈ 65.5 counts = 1 °/s.

  // Tilt from gravity alone. Upright, gravity is all on Z (z = 1, x = 0) -> 0 deg.
  // Tipped by an angle t, gravity splits: z = cos t, x = -sin t, so atan2(-x, z) = t.
  // atan2 never divides by zero and keeps the correct sign in every direction.
  // The minus on x makes a positive angle the same direction as a positive gyro rate.
  accelAngle = atan2f(-x, z) * RAD_TO_DEG;

  // norm2 is the total acceleration squared (in g^2). At rest the sensor feels only gravity,
  // so the total is 1 g and norm2 = 1. The reading is trusted only if the total is within 25% of gravity. 
  // Outside that range the robot is being bumped, shaken or hit, so the angle above is unreliable: accelOK = false makes the filter
  // use the gyro alone for this update.
  float norm2 = x*x + y*y + z*z;
  accelOK =norm2 >= 0.75f*0.75f && norm2 <= 1.25f*1.25f;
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

  // Encoders: D2 and D3 are the Uno's two interrupt pins. CHANGE = count both edges.
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), onTickA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), onTickB, CHANGE);

  Serial.begin(115200);
  Wire.begin();
  Wire.setWireTimeout(3000, true);
  if (!mpu.begin() || !imuBus.begin()) haltWithMessage(F("MPU6050 missing"));
  Wire.setClock(400000);

  // Accelerometer range: the largest acceleration it can measure. Smaller range = finer steps.
  //   MPU6050_RANGE_2_G   16384 counts/g   <- used: the robot feels ~1 g of gravity plus small
  //   MPU6050_RANGE_4_G    8192 counts/g      accelerations, so +/-2 g never clips and gives the
  //   MPU6050_RANGE_8_G    4096 counts/g      finest angle resolution. Larger ranges only help
  //   MPU6050_RANGE_16_G   2048 counts/g      for hard impacts.
  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);

  // Gyro range: the fastest rotation it can measure before the reading clips (sticks at max).
  //   MPU6050_RANGE_250_DEG   131  counts/(deg/s)   too tight: fall can rotate faster
  //   MPU6050_RANGE_500_DEG   65.5 counts/(deg/s)   <- used: covers fast falls with margin and
  //   MPU6050_RANGE_1000_DEG  32.8 counts/(deg/s)      still has fine resolution (0.015 deg/s).
  //   MPU6050_RANGE_2000_DEG  16.4 counts/(deg/s)   only for very fast spins; coarser steps.
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);

  // Digital low-pass filter inside the IMU (one setting for both accel and gyro).
  // Lower bandwidth removes more motor vibration but delays the readings more (datasheet):
  //   MPU6050_BAND_260_HZ  ~0-1 ms delay    noisiest; 
  //   MPU6050_BAND_184_HZ  ~2 ms
  //   MPU6050_BAND_94_HZ   ~3 ms            reasonable alternative if more speed is needed
  //   MPU6050_BAND_44_HZ   ~4.9 ms  <- used: below the 100 Hz limit of our 200 Hz loop
  //   MPU6050_BAND_21_HZ   ~8.5 ms             (no aliasing) with only ~5 ms of delay
  //   MPU6050_BAND_10_HZ   ~13.8 ms         smooth but slow: robot oscillates
  //   MPU6050_BAND_5_HZ    ~19 ms
  mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);

  // How often the IMU puts a new reading in its registers:
  //   sample rate = 1000 Hz / (1 + divisor) 
  //   0 -> 1000 Hz (every 1 ms)  <- used     4 -> 200 Hz (every 5 ms)     255 -> ~3.9 Hz
  // The 5 ms control loop is not synchronized with the sensor, so a reading can be up to one
  // sample period old. At 0 it is at most 1 ms old; at 4
  // it could be up to 5 ms old. 
  mpu.setSampleRateDivisor(0);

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
  Serial.print(F(",KV=")); Serial.print(KV);
  Serial.print(F(",KX=")); Serial.print(KX);
  Serial.print(F(",tickmm=")); Serial.print(M_PER_TICK * 1000.0f, 1);
  Serial.print(F(",trim=")); Serial.print(BALANCE_TRIM_DEG);
  Serial.print(F(",startR=")); Serial.print(RIGHT_START_POS);
  Serial.print(F(",startL=")); Serial.print(LEFT_START_POS);
  Serial.print(F(",maxPWM=")); Serial.println(MAX_PWM);
#if LOG_MODE == 1
  // spd_x100 = wheel speed in cm/s, pos_cm = distance from home in cm
  Serial.print(F("csv:t_ms,d7,deg_x10,dps_x10,demand,pwmR,pwmL,tgt_x10,spd_x100,pos_cm,sat,err,skip,hz="));
  Serial.println(1000000UL / (LOOP_US * LOG_EVERY));
#endif
  lastLoopUs = micros();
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

void loop() {
  if (driving && digitalRead(ARM_PIN) == HIGH) stopMotors();

  unsigned long now = micros();
  unsigned long elapsed = now - lastLoopUs;
  if (elapsed < LOOP_US) return;
  lastLoopUs = now;

  // peakLoopUs = longest gap (in microseconds) between two control updates in the current
  // 200 ms report window. Normal is ~5000-5050; over 7500 means an
  // update ran late (err counts it).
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
    speedEst = 0;
    targetAngle = BALANCE_TRIM_DEG;
    return;
  }

  tilt -= angleOffset;
  rate -= gyroBias;

  // dt = time since the previous update, in seconds (elapsed is in microseconds; 1e-6 = 0.000001).
  // Normally ~0.005 s. 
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

  // ---- Speed loop ----
  // Copy the encoder values with interrupts paused, so a tick can't change them mid-copy
  // (the Uno reads a 4-byte value one byte at a time).
  noInterrupts();
  long ticksSum = ticksA + ticksB;
  unsigned long nowUs = micros();
  unsigned long pA = periodUsA, sinceA = nowUs - lastTickUsA;
  unsigned long pB = periodUsB, sinceB = nowUs - lastTickUsB;
  int8_t dA = tickDirA, dB = tickDirB;
  interrupts();

  // Robot speed = average of the two wheels, smoothed over SPEED_TAU_S (each update closes
  // dt/(tau+dt), ~5% at 5 ms, of the gap). Measured all the time, even with D7 open.
  float rawSpeed = 0.5f * (wheelSpeed(pA, sinceA, dA) + wheelSpeed(pB, sinceB, dB));
  speedEst += (dt / (SPEED_TAU_S + dt)) * (rawSpeed - speedEst);

  // Home = where the robot was when balancing started. Re-homed while D7 is open and while
  // the robot lies fallen (past CRASH_DEG), so standing it back up starts from where it stands.
  if (!armed || fabsf(angle) > CRASH_DEG) homeTicks = ticksSum;
  posM = (ticksSum - homeTicks) * (0.5f * M_PER_TICK);   // average of both wheels, in m

  if (!armed) {
    targetAngle = BALANCE_TRIM_DEG;   // D7 open: motors are off
  } else {
    // Target lean = trim, minus a lean against the rolling and against the distance from home:
    //   KV * speedEst -> brakes: rolling forward makes the robot lean back
    //   KX * posM     -> returns: being ahead of home makes the robot lean back toward it
    // constrain() keeps the speed loop within +/-TARGET_LIMIT_DEG of the trim, so it can never
    // ask for enough lean to tip the robot over.
    targetAngle = BALANCE_TRIM_DEG + constrain(-(KV * speedEst + KX * posM),
                                               -TARGET_LIMIT_DEG, TARGET_LIMIT_DEG);
  }

  // PD
  float error = angle - targetAngle;
  float pd = KP * error + KD * rate;
  if (!armed) {
    integralPwm = 0;
  } else if (fabsf(pd + integralPwm) < MAX_PWM - MAX_START) {  // freeze once either motor is pinned
    integralPwm = constrain(integralPwm, -I_LIMIT, I_LIMIT);
  }

  // Keep estimating tilt 
  float demand = pd + integralPwm;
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
    if (Serial.availableForWrite() >= 62) {   // the longest line is ~62 bytes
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
    Serial.print(F(" spd=")); Serial.print(speedEst, 2);   // m/s
    Serial.print(F(" pos=")); Serial.print(posM, 2);       // m from home
    Serial.print(F(" err=")); Serial.println(errCount);
    peakLoopUs = 0;
    satCount = 0;
  }
#endif
}