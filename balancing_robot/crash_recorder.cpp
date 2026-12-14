// crash_recorder.cpp - see crash_recorder.h.
#include "crash_recorder.h"

#if CRASH_RECORDER
  struct CrashSample { int16_t deg10, dps10, demand; int8_t tgt10, spd100; };  // 8 bytes
  static CrashSample crashBuf[CRASH_SAMPLES];
  static uint8_t crashHead = 0, crashCount = 0, crashTick = 0;
  static bool crashArmed = true;
  static const int16_t GLITCH_MARK = -32768;  // a sample with this angle marks an IMU failure

  static int16_t to16(float v) { return (int16_t)constrain(lroundf(v), -32767L, 32767L); }
  static int8_t to8(float v) { return (int8_t)constrain(lroundf(v), -127L, 127L); }

  static void crashPush(int16_t deg10, int16_t dps10, int16_t demand, int8_t tgt10, int8_t spd100) {
    crashBuf[crashHead] = {deg10, dps10, demand, tgt10, spd100};
    crashHead = (crashHead + 1) % CRASH_SAMPLES;
    if (crashCount < CRASH_SAMPLES) ++crashCount;
  }

  void crashSample(float deg, float dps, float demand, float tgt, float spd) {
    if (++crashTick >= CRASH_EVERY) {
      crashTick = 0;
      crashPush(to16(deg * 10), to16(dps * 10), to16(demand), to8(tgt * 10), to8(spd * 100));
    }
  }

  void crashMarkGlitch() {
    crashPush(GLITCH_MARK, 0, 0, 0, 0);
  }

  bool crashTripped(bool armed, float deg) {
    if (fabsf(deg) < REARM_DEG) crashArmed = true;
    if (crashArmed && armed && fabsf(deg) > CRASH_DEG) {
      crashArmed = false;
      return true;
    }
    return false;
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
