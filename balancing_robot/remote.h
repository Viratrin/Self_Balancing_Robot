// remote.h - receiving joystick commands from the ESP8266 (sketch in esp_remote/).
#pragma once
#include "config.h"

extern float speedCmd, turnCmd;      // latest valid command: m/s, PWM
extern unsigned long lastRemoteMs;   // when the last valid message arrived (millis)
extern uint16_t remoteBad;           // messages rejected (wrong format or check value)

#if REMOTE
void remoteBegin();   // starts the software serial receiver on D4
void readRemote();    // reads whatever bytes have arrived; never waits
#endif
