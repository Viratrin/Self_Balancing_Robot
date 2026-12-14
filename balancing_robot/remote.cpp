// remote.cpp - see remote.h.
#include "remote.h"
#include <SoftwareSerial.h>

// ---- Remote control receiving ----
float speedCmd = 0, turnCmd = 0;   // latest valid command: m/s, PWM
unsigned long lastRemoteMs = 0;    // when the last valid message arrived
uint16_t remoteBad = 0;            // messages rejected (wrong format or check value)

static SoftwareSerial remote(REMOTE_RX, REMOTE_TX);
static uint8_t remoteMsg[3];          // forward+100, turn+100, check
static uint8_t remoteLen = 3;         // bytes received since the 0xFF start marker (3 = waiting)

void remoteBegin() {
  // Software serial receiver on D4 for the ESP. The Uno's real serial port (D0/D1) stays on
  // USB for uploading and logging. While a byte arrives the Uno can't
  // service other interrupts, so messages are kept to 4 bytes.
  remote.begin(REMOTE_BAUD);
}

// Reads whatever bytes have arrived. 0xFF starts a message; the next 3 bytes
// are forward, turn and check. 0xFF can't appear inside a message (the others are 0..200),
// so a lost byte only costs that one message.
void readRemote() {
  // SoftwareSerial collects incoming bytes in a small buffer in the background. Take out
  // everything that is waiting now (usually 0 or 4 bytes) and return; never wait for more.
  // A message can arrive split across two calls: remoteMsg and remoteLen remember the
  // bytes received so far between calls.
  while (remote.available()) {
    uint8_t b = remote.read();   // the oldest byte not yet read

    // 0xFF is the start marker. Only the marker can be 255, so seeing it always means
    // "a new message starts here": forget any half-received message and start counting.
    if (b == 0xFF) { remoteLen = 0; continue; }

    // remoteLen is already 3: the last message is complete.
    if (remoteLen >= 3) continue;

    // Store the byte in the next free slot: [0] = forward, [1] = turn, [2] = check.
    remoteMsg[remoteLen++] = b;

    // Fewer than 3 bytes since the marker: the message isn't complete yet. Keep reading.
    if (remoteLen < 3) continue;

    // fb = forward byte, tb = turn byte: joystick % + 100, so 0..200 with 100 = centre.
    uint8_t fb = remoteMsg[0], tb = remoteMsg[1];

    // Reject damaged messages: each value must be 0..200, and the check byte must equal
    // (fb + 3*tb) % 199, computed the same way on the ESP. A flipped bit or a lost byte
    // almost always breaks this. The 3x also catches fb and tb arriving swapped.
    // A rejected message is counted in remoteBad (bad= in the readable log), and the previous
    // command stays in place.
    if (fb > 200 || tb > 200 || remoteMsg[2] != (fb + 3 * tb) % 199) {
      if (remoteBad < 65535) ++remoteBad;   // stop at the maximum instead of wrapping to 0
      continue;
    }

    // Turn the bytes back into commands. (int) first: fb is unsigned, so fb - 100 could
    // not go negative without it. fb - 100 is the joystick % (-100..100), then scaled:
    //   forward: full stick = MAX_DRIVE_SPEED m/s, e.g. fb 150 -> +50% -> +0.06 m/s
    //   turn:    full stick = MAX_TURN_PWM difference between the wheels; TURN_SIGN flips
    //            the direction if left and right come out swapped
    speedCmd = ((int)fb - 100) * (MAX_DRIVE_SPEED / 100.0f);
    turnCmd = ((int)tb - 100) * (MAX_TURN_PWM / 100.0f) * TURN_SIGN;

    // Record when the last good message arrived. If none arrives for REMOTE_TIMEOUT_MS
    // (0.5 s), updateSpeedLoop() treats the command as 0 and the robot stops driving.
    lastRemoteMs = millis();
  }
}
