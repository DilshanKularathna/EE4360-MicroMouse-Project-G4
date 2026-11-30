#ifndef GLOBALS_H
#define GLOBALS_H

#include <Arduino.h>
#include "config.h"   // TURN_SPEED and the other settings used to come from here too

// Variables shared between libraries and sketches. All defined in lib/MotorDriver/MotorDriver.cpp.
// (Settings are in config.h.)

// --- Wheel encoders (updated in the encoder interrupts) ---
extern volatile long leftEncoderCount;
extern volatile long rightEncoderCount;

// --- Robot heading in maze directions (NORTH..WEST), updated by turns ---
extern int currentHeading;

// --- Legacy: used only inside MotorDriver.cpp (moveDistanceCM) and the old test
//     Arduino_Test/motor_test/motor_driver_with_gyro.cpp. The maze code uses
//     frontDist / leftDist / rightDist (Ultrasonic library) instead. ---
extern float frontDistance;
extern float leftDistance;
extern float rightDistance;
extern bool  isMovingForward;
extern bool  isTurning;
extern float lastError;
extern float integralError;

#endif // GLOBALS_H
