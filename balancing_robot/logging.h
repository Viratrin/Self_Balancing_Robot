// logging.h - everything printed to USB: the startup settings, the CSV stream (LOG_MODE 1)
// or the readable line (LOG_MODE 0), and the counters they report.
#pragma once
#include "config.h"

extern unsigned long peakLoopUs;   // longest gap between control updates in the current window

void countError();                          // err: IMU read failure or late control update
void countSaturation(int pwmR, int pwmL);   // sat: a motor at +/-MAX_PWM this update
void printConfig();                         // the "cfg:" line (and the "csv:" header in LOG_MODE 1)
void logUpdate(bool armed, float rate, float demand, int pwmR, int pwmL);  // once per control update
