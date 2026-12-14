// balancing_robot.ino - the sketch you open and upload. It only wires the modules together:
// setup() starts each part, and loop() runs one control update every LOOP_US (5 ms).
// The Arduino IDE compiles every .h/.cpp in this folder along with it (they show as tabs).
//
//   config.h            pins, tuning values, feature switches (REMOTE, LOG_MODE, CRASH_RECORDER)
//   motors.h/.cpp       TB6612 driver: drive, stop, demand -> PWM per motor
//   encoders.h/.cpp     wheel encoder ticks (interrupts) and wheel speed
//   imu.h/.cpp          MPU-6050 setup, calibration, reading tilt and rate
//   remote.h/.cpp       joystick commands from the ESP8266 on D4
//   balance.h/.cpp      tilt filter, speed/position loop, PD controller
//   crash_recorder.h/.cpp   last 0.8 s before a fall, printed once
//   logging.h/.cpp      cfg line, CSV / readable log, err and sat counters
#include "config.h"
#include "motors.h"
#include "encoders.h"
#include "imu.h"
#include "remote.h"
#include "balance.h"
#include "crash_recorder.h"
#include "logging.h"

unsigned long lastLoopUs = 0;   // when the last control update started (micros)

void setup() {
  motorsBegin();
  encodersBegin();
#if REMOTE
  remoteBegin();
#endif

  Serial.begin(115200);
  imuBegin();
  calibrateImu();
  Serial.println(F("Ready. D7 to GND enables motors"));
  printConfig();
  lastLoopUs = micros();
}

void loop() {
  if (driving && digitalRead(ARM_PIN) == HIGH) stopMotors();

  unsigned long now = micros();
  unsigned long elapsed = now - lastLoopUs;
  if (elapsed < LOOP_US) return;

#if REMOTE
  readRemote();   // pick up any new joystick command (takes no time if nothing arrived)
#endif

  // No good reading for 50 ms means something is really wrong (IMU or wiring): full reset below.
  bool stalled = elapsed > 50000UL;
  float tilt, rate;
  bool accelOK;
  if (!stalled && !readTilt(tilt, rate, accelOK)) {
    // One failed read: try again on the very next pass through loop() instead of resetting.
    // lastLoopUs is left unchanged, so the retry's dt still covers all the time since the
    // last good reading and the gyro angle stays correct. (Resetting here used to re-seed the
    // angle from the accelerometer, which can be degrees off while moving: a sudden lurch.)
    countError();
    return;
  }
  lastLoopUs = now;

  // peakLoopUs = longest gap (in microseconds) between two control updates in the current
  // 200 ms report window. Normal is ~5000-5050; over 7500 means an
  // update ran late (err counts it).
  peakLoopUs = max(peakLoopUs, elapsed);

  if (elapsed > LOOP_US * 3 / 2) countError();  // ran late

  if (stalled) {
    countError();
    #if CRASH_RECORDER
        crashMarkGlitch();
    #endif
    stopMotors();
    resetAfterStall();
    return;
  }

  tilt -= angleOffset;
  rate -= gyroBias;

  // dt = time since the previous update, in seconds (elapsed is in microseconds; 1e-6 = 0.000001).
  // Normally ~0.005 s.
  float dt = elapsed * 1e-6f;
  if (!updateAngle(tilt, rate, accelOK, dt)) return;

  // armed = D7 grounded AND the start gate passed (the robot has come near balance since D7
  // was grounded). Until then everything behaves as if D7 were open: motors off, home and
  // target reset. The log's d7 column shows 1 while waiting at the gate.
  bool armed = startGate(digitalRead(ARM_PIN) == LOW);

  updateSpeedLoop(armed, dt);
  float demand = balanceDemand(armed, rate);

  // Turning: one motor gets demand + turn, the other demand - turn. The average push (which
  // balancing depends on) stays the same; only the difference between the wheels changes.
  int pwmR = armed ? motorCommand(demand + turnSet, RIGHT_START_POS, RIGHT_START_NEG) : 0;
  int pwmL = armed ? motorCommand(demand - turnSet, LEFT_START_POS, LEFT_START_NEG) : 0;
  driveMotors(pwmR, pwmL);
  countSaturation(pwmR, pwmL);

#if CRASH_RECORDER
  crashSample(angle, rate, demand, targetAngle, speedEst);
  if (crashTripped(armed, angle)) {
    stopMotors();            // it has fallen; stop while printing (takes ~0.3 s)
    crashDump();
    lastLoopUs = micros();   // don't count the printing time as a stalled loop
    return;
  }
#endif

  logUpdate(armed, rate, demand, pwmR, pwmL);
}
