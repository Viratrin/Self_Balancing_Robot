// encoders.cpp - see encoders.h.
#include "encoders.h"

// ---- Encoder counting (runs in interrupts) ----
// The interrupt functions run instantly on every change of an encoder signal, even in the
// middle of other code, so no tick is missed. volatile = can change at any moment.
static volatile long ticksA = 0, ticksB = 0;                     // position in ticks, signed
static volatile unsigned long lastTickUsA = 0, lastTickUsB = 0;  // when the last tick arrived (micros)
static volatile unsigned long periodUsA = 0, periodUsB = 0;      // time between the last two ticks
volatile int8_t dirA = 1, dirB = 1;          // direction each motor was last driven (set in driveMotors)
static volatile int8_t tickDirA = 1, tickDirB = 1;  // direction given to the last counted tick

static void onTickA() {
  unsigned long now = micros();
  if (now - lastTickUsA < MIN_TICK_US) return;   // impossibly soon after the last tick: noise
  periodUsA = now - lastTickUsA;
  lastTickUsA = now;
  ticksA += dirA;
  tickDirA = dirA;
}

static void onTickB() {
  unsigned long now = micros();
  if (now - lastTickUsB < MIN_TICK_US) return;
  periodUsB = now - lastTickUsB;
  lastTickUsB = now;
  ticksB += dirB;
  tickDirB = dirB;
}

void encodersBegin() {
  // Encoders: D2 and D3 are the Uno's two interrupt pins. CHANGE = count both edges.
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), onTickA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), onTickB, CHANGE);
}

// Copy the encoder values with interrupts paused, so a tick can't change them mid-copy
// (the Uno reads a 4-byte value one byte at a time).
EncoderSnapshot readEncoders() {
  EncoderSnapshot s;
  noInterrupts();
  s.ticksSum = ticksA + ticksB;
  unsigned long nowUs = micros();
  s.periodA = periodUsA; s.sinceA = nowUs - lastTickUsA;
  s.periodB = periodUsB; s.sinceB = nowUs - lastTickUsB;
  s.dA = tickDirA; s.dB = tickDirB;
  interrupts();
  return s;
}

// Speed of one wheel in m/s: one tick of travel divided by the time between ticks.
// If the next tick is already later than the last gap, the wheel must be slowing, so the time
// since the last tick is used instead. No tick for SPEED_TIMEOUT_US: stopped.
float wheelSpeed(unsigned long periodUs, unsigned long sinceUs, int8_t dir) {
  if (periodUs == 0 || sinceUs > SPEED_TIMEOUT_US) return 0.0f;
  unsigned long t = max(periodUs, sinceUs);
  return dir * (M_PER_TICK * 1e6f) / t;
}
