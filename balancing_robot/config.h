// config.h - every pin, tuning value and feature switch, in one place.
// To retune the robot, this is normally the only file you need to change.
#pragma once
#include <Arduino.h>

// ---- Pins and motor directions ----
const uint8_t ARM_PIN = 7, STBY = 6;
const uint8_t AIN1 = 13, AIN2 = 12, PWMA = 11;
const uint8_t BIN1 = 8, BIN2 = 9, PWMB = 10;
const int RIGHT_SIGN = 1, LEFT_SIGN = 1;

// ---- Balance controller ----
const float KP = 90.0f;  // PWM units per degree
const float KD = 1.8f;   // PWM units per degree/second

const float I_LIMIT = 50.0f; // most PWM the integral term may ever contribute


// Start-up PWM added separately for each motor, ramped in over the first 8 demand units.
// RIGHT_* = driver channel A (pins 13/12/11), LEFT_* = channel B (pins 8/9/10).
// The channel-A gearmotor is the stiff one: it needs about twice the PWM to start
// (measured in the air: ~62 vs ~30), so channel A gets the bigger boost.
// POS = the direction a positive command drives (catching a positive lean),
// NEG = the other way. Change only these to retune.

// With the robot's weight on the wheels they need much more: on 2026-12-13 the wheels stayed
// still at up to ~160 (A) / ~130 (B) PWM while the robot tipped, so it was 1.5 deg over before
// they rolled. 90/60 made the motors chatter (direction flipping ~8 times a second, robot
// shaking +/-1-2 deg) and still didn't free the wheels, so this is the middle: 75/45.
// We have two because the motor might be stiffer in one direction than the other, not tested yet.
const int RIGHT_START_POS = 75, RIGHT_START_NEG = 75;   // channel A, stiff motor (was 60, then 90)
const int LEFT_START_POS  = 45, LEFT_START_NEG  = 45;   // channel B (was 30, then 60)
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
// Values: KV 3 asks for 1.2 deg of braking lean at 0.4 m/s; KX 1.5 asks for 1 deg of
// lean back toward home at 0.67 m away.

// ---- Fixed balance angle ----
// The accelerometer angle (absolute, deg) at which this robot balances. It is set by where the
// weight sits over the axle, so it doesn't change from run to run, and 0 deg in the code means
// exactly this. Measured from logs as: calibration angle (acc0) + average deg while balancing in
// place. 2026-12-13 run: -2.74 (5 s windows: -2.81, -2.77, -2.67, -2.71). Hand-held calibrations
// that day ranged from -1.0 to -3.6, which is why balancing depended on a lucky calibration.
// Re-measured later on 2026-12-13 (after rewiring a motor and new batteries; every fall had gone
// backward): motors off, held at the weightless point by fingertips. Steady stretches averaged
// +1.21 and +1.33 deg against -2.74, so -2.74 + 1.27 = -1.47. (A third try sat at -0.42, but the
// person holding it rated the other two as the good ones.)
// Re-measure if the IMU, the battery or anything heavy moves: balance in place (or hold it
// weightless with the motors off), average the logged deg, and add it to this number.
// USE_FIXED_BALANCE_ANGLE 0 goes back to taking 0 deg from the pose held at startup.
#define USE_FIXED_BALANCE_ANGLE 1
const float BALANCE_ANGLE_DEG = -2.0f;   // was -2.74

// BALANCE_TRIM_DEG: extra lean added to the target (deg). Leave at 0 with a fixed balance angle.
const float BALANCE_TRIM_DEG = 0.0f;

// Start gate: after D7 is grounded, the motors stay off until the robot's lean comes within
// START_GATE_DEG of balance; from then on they run as normal until D7 is opened again.
// Without it, grounding D7 while holding the robot a few degrees off (or before calibration
// ends) starts the motors with a full kick: on 2026-12-13 two runs started at +2.6/+3.0 deg
// with PWM ~240 and fell within 2 s. To start: ground D7, then tilt the robot slowly through
// upright with your fingertips until the motors engage, and let go.
const float START_GATE_DEG = 0.2f;   // was 0.5: felt too far off balance when the motors engaged
const float KV = 6.0f;               // degrees of lean per m/s of rolling speed
                                     // (was 5: on 2026-12-13 a late, too-strong brake after a
                                     // forward drift tipped it over backward)
const float KX = 1.5f;               // degrees of lean per m away from home (was 3: on 2026-12-13
                                     // it caused a ~6 s back-and-forth that grew until it fell)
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

// ---- Remote control (ESP8266 on D4, sketch in esp_remote/) ----
// The ESP sends 4 bytes 10 times a second: 0xFF, forward+100, turn+100, check
// (forward and turn are -100..100 = joystick %). See esp_remote.ino for the format.
// Forward/back sets a speed target: "home" moves along at that speed, so the speed loop
// leans the robot into the motion and holds it. Turn adds PWM to one motor and takes it
// from the other. With no valid message for REMOTE_TIMEOUT_MS both go back to 0.
// REMOTE 0 removes all of this: the robot then behaves exactly as before.
#define REMOTE 1
const uint8_t REMOTE_RX = 4, REMOTE_TX = 5;  // D4 <- NodeMCU D4. D5 is reserved but left unconnected
const long REMOTE_BAUD = 38400;              // must match UNO_BAUD in esp_remote.ino
// Driving is kept gentle on purpose. The motors top out near 0.5 m/s, and the robot needs spare
// speed and torque to catch itself; the 2026-12-12 fall happened at a 0.30 m/s command, 0.30 m
// lag and ~4 deg of lean with both motors pinned at 255. At 0.12 m/s with a 0.10 m lag limit it
// barely moved (~0.04 m/s): the lean asked for was about the same as the lean friction needs.
// Raise these only in small steps.
const float MAX_DRIVE_SPEED = 0.12f;         // m/s at full joystick (was 0.30, 0.12, 0.20; at 0.20 forward/back
                                             // usually toppled it)
const float MAX_TURN_PWM = 40.0f;            // PWM difference between the wheels at full joystick
const int TURN_SIGN = 1;                     // -1 if the robot turns the opposite way to the joystick
const float DRIVE_ACCEL = 0.08f;             // m/s per second: how fast the speed target may change
                                             // (was 0.5, then 0.25). Full speed is reached in ~1.5 s.
const float TURN_RATE = 200.0f;              // PWM per second: how fast the turn may change
const float DRIVE_LAG_LIMIT_M = 0.25f;       // while driving, home never runs further ahead than this (was 0.30, then 0.10)
const unsigned long REMOTE_TIMEOUT_MS = 500; // no valid message for this long: stop driving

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
const uint8_t CRASH_SAMPLES = 80;    // 80 samples x 10 ms = the last 0.8 s (was 100; the remote's
                                     // receive buffer needed the RAM)
const float CRASH_DEG = 30.0f;
const float REARM_DEG = 10.0f;
