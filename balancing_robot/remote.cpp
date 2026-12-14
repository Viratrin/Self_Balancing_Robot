// remote.cpp - see remote.h.
#include "remote.h"
#include <SoftwareSerial.h>

// ---- Remote control receiving ----
float speedCmd = 0, turnCmd = 0;   // latest valid command: m/s, PWM
unsigned long lastRemoteMs = 0;    // when the last valid message arrived
uint16_t remoteBad = 0;            // messages rejected (wrong format or check value)

#if REMOTE
  static SoftwareSerial remote(REMOTE_RX, REMOTE_TX);
  static uint8_t remoteMsg[3];          // forward+100, turn+100, check
  static uint8_t remoteLen = 3;         // bytes received since the 0xFF start marker (3 = waiting)

  void remoteBegin() {
    // Software serial receiver on D4 for the ESP. The Uno's real serial port (D0/D1) stays on
    // USB for uploading and logging. While a byte arrives (~0.26 ms at 38400) the Uno can't
    // service other interrupts, so messages are kept to 4 bytes (~1 ms).
    remote.begin(REMOTE_BAUD);
  }

  // Reads whatever bytes have arrived (never waits). 0xFF starts a message; the next 3 bytes
  // are forward, turn and check. 0xFF can't appear inside a message (the others are 0..200),
  // so a lost byte only costs that one message.
  void readRemote() {
    while (remote.available()) {
      uint8_t b = remote.read();
      if (b == 0xFF) { remoteLen = 0; continue; }   // start of a new message
      if (remoteLen >= 3) continue;                 // stray byte between messages: ignore
      remoteMsg[remoteLen++] = b;
      if (remoteLen < 3) continue;

      uint8_t fb = remoteMsg[0], tb = remoteMsg[1];
      if (fb > 200 || tb > 200 || remoteMsg[2] != (fb + 3 * tb) % 199) {
        if (remoteBad < 65535) ++remoteBad;         // damaged: keep the previous command
        continue;
      }
      speedCmd = ((int)fb - 100) * (MAX_DRIVE_SPEED / 100.0f);
      turnCmd = ((int)tb - 100) * (MAX_TURN_PWM / 100.0f) * TURN_SIGN;
      lastRemoteMs = millis();
    }
  }
#endif
