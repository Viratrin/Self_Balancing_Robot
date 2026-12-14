// balance.h - the controller: tilt estimate (complementary filter), speed/position loop
// (target lean from the encoders and the remote), and the PD that turns lean into demand.
#pragma once
#include "config.h"

extern float angle;         // estimated lean (deg, 0 = calibration pose)
extern float targetAngle;   // lean the PD is holding (deg)
extern float speedEst;      // smoothed wheel speed (m/s)
extern float posM;          // distance from home (m)
extern float speedSet;      // ramped speed command the controller uses (m/s)
extern float turnSet;       // ramped turn command the controller uses (PWM)

// Updates the tilt estimate. Returns false while it is still waiting for a trustworthy
// accelerometer reading to start from (motors stay off until then).
bool updateAngle(float tilt, float rate, bool accelOK, float dt);
// Start gate: true once the robot has come within START_GATE_DEG of balance with D7 grounded,
// until D7 is opened again. While it returns false the motors stay off.
bool startGate(bool jumperGrounded);
// Encoders + remote -> speedEst, posM, speedSet, turnSet, targetAngle.
void updateSpeedLoop(bool armed, float dt);
// PD (plus the integral term) -> demand in PWM units.
float balanceDemand(bool armed, float rate);
// After a stalled loop: start the angle afresh and clear the controller state.
void resetAfterStall();
