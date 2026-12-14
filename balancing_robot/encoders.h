// encoders.h - the two Hall wheel encoders: tick counting (in interrupts) and wheel speed.
#pragma once
#include "config.h"

// Direction each motor was last driven (set by driveMotors()). The sensors can't tell
// direction, so every tick is counted in this direction.
extern volatile int8_t dirA, dirB;

// A consistent copy of the encoder state, taken with interrupts paused.
struct EncoderSnapshot {
  long ticksSum;                   // ticks A + B: position, signed
  unsigned long periodA, sinceA;   // wheel A: time between its last two ticks, time since the last
  unsigned long periodB, sinceB;   // wheel B: the same
  int8_t dA, dB;                   // direction given to each wheel's last counted tick
};

void encodersBegin();             // pin setup and interrupts on D2/D3
EncoderSnapshot readEncoders();
float wheelSpeed(unsigned long periodUs, unsigned long sinceUs, int8_t dir);  // m/s
