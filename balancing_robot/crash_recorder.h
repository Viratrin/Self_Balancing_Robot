// crash_recorder.h - keeps the last 0.8 s of samples in RAM and prints them once when the
// robot falls (lines start with "c,"). Switched on/off with CRASH_RECORDER in config.h.
#pragma once
#include "config.h"

#if CRASH_RECORDER
// Called every control update; stores one sample every CRASH_EVERY updates.
void crashSample(float deg, float dps, float demand, float tgt, float spd);
// Records an IMU failure (printed as "GLITCH" in the dump).
void crashMarkGlitch();
// True once when the robot passes CRASH_DEG with D7 grounded; re-arms under REARM_DEG.
bool crashTripped(bool armed, float deg);
// Prints the buffer, oldest to newest, then empties it.
void crashDump();
#endif
