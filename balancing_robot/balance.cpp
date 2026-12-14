// balance.cpp - see balance.h.
#include "balance.h"
#include "encoders.h"
#include "remote.h"

float angle = 0;
float integralPwm = 0; // integral term, already multiplied by KI (PWM units)
float speedEst = 0, posM = 0, targetAngle = BALANCE_TRIM_DEG; // speed loop: m/s, m from home, deg
float speedSet = 0, turnSet = 0;   // ramped versions of the remote command the controller uses
static float homeOffsetM = 0;      // how far home has moved because of driving (m)
static long homeTicks = 0;  // encoder position (ticks A + B) where the current balancing run started
static bool needsAngleSeed = true;

bool updateAngle(float tilt, float rate, bool accelOK, float dt) {
  if (needsAngleSeed) {
    if (!accelOK) return false; // motors already off until a valid tilt is available
    angle = tilt;
    needsAngleSeed = false;
  } else {
    angle += rate * dt;
    if (accelOK) angle += (dt / (FILTER_TAU_S + dt)) * (tilt - angle);
  }
  return true;
}

bool startGate(bool jumperGrounded) {
  static bool started = false;
  if (!jumperGrounded) started = false;   // D7 open: wait for the gate again next time
  else if (!started && fabsf(angle - BALANCE_TRIM_DEG) < START_GATE_DEG) started = true;
  return started;
}

void updateSpeedLoop(bool armed, float dt) {
  // ---- Speed loop ----
  EncoderSnapshot enc = readEncoders();

  // Robot speed = average of the two wheels, smoothed over SPEED_TAU_S (each update closes
  // dt/(tau+dt), ~5% at 5 ms, of the gap). Measured all the time, even with D7 open.
  float rawSpeed = 0.5f * (wheelSpeed(enc.periodA, enc.sinceA, enc.dA) +
                           wheelSpeed(enc.periodB, enc.sinceB, enc.dB));
  speedEst += (dt / (SPEED_TAU_S + dt)) * (rawSpeed - speedEst);

  // Home = where the robot should be. Re-homed while D7 is open and while the robot lies
  // fallen (past CRASH_DEG), so standing it back up starts from where it stands.
  bool reHome = !armed || fabsf(angle) > CRASH_DEG;
  if (reHome) homeTicks = enc.ticksSum;

  // ---- Remote commands ----
  // Ramp toward the latest command (0 if messages stopped), so a sudden joystick move becomes
  // a smooth change the balance can follow. Home moves along at the commanded speed.
  bool fresh = REMOTE && millis() - lastRemoteMs < REMOTE_TIMEOUT_MS;
  if (reHome) {
    speedSet = turnSet = homeOffsetM = 0;
  } else {
    float speedGoal = fresh ? speedCmd : 0.0f;
    float turnGoal = fresh ? turnCmd : 0.0f;
    speedSet += constrain(speedGoal - speedSet, -DRIVE_ACCEL * dt, DRIVE_ACCEL * dt);
    turnSet += constrain(turnGoal - turnSet, -TURN_RATE * dt, TURN_RATE * dt);
    homeOffsetM += speedSet * dt;
  }

  // Distance from home in m (average of both wheels). With the joystick centred, home stays
  // where balancing started, exactly as before.
  posM = (enc.ticksSum - homeTicks) * (0.5f * M_PER_TICK) - homeOffsetM;
  // While driving, a robot that can't keep up (carpet, slope) would fall further and further
  // behind the moving home and then surge to catch up after you let go. So while driving,
  // home is held back to at most DRIVE_LAG_LIMIT_M from the robot.
  if (speedSet != 0.0f) {
    float lag = constrain(posM, -DRIVE_LAG_LIMIT_M, DRIVE_LAG_LIMIT_M);
    homeOffsetM += posM - lag;
    posM = lag;
  }

  if (!armed) {
    targetAngle = BALANCE_TRIM_DEG;   // D7 open: motors are off
  } else {
    // Target lean = trim, minus a lean against the speed error and the distance from home:
    //   KV * (speedEst - speedSet) -> brakes when faster than commanded (rolling forward with
    //                                 the joystick centred makes it lean back), and leans it
    //                                 forward to speed up when slower than commanded
    //   KX * posM                  -> returns: being ahead of home makes it lean back toward it
    // constrain() keeps the speed loop within +/-TARGET_LIMIT_DEG of the trim, so it can never
    // ask for enough lean to tip the robot over.
    targetAngle = BALANCE_TRIM_DEG + constrain(-(KV * (speedEst - speedSet) + KX * posM),
                                               -TARGET_LIMIT_DEG, TARGET_LIMIT_DEG);
  }
}

float balanceDemand(bool armed, float rate) {
  // PD
  float error = angle - targetAngle;
  float pd = KP * error + KD * rate;
  if (!armed) {
    integralPwm = 0;
  } else if (fabsf(pd + integralPwm) < MAX_PWM - MAX_START) {  // freeze once either motor is pinned
    integralPwm = constrain(integralPwm, -I_LIMIT, I_LIMIT);
  }
  return pd + integralPwm;
}

void resetAfterStall() {
  needsAngleSeed = true;
  integralPwm = 0;
  speedEst = 0;
  targetAngle = BALANCE_TRIM_DEG;
}
