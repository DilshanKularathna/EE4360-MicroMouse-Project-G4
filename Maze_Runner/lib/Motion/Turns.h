#ifndef TURNS_H
#define TURNS_H

#include <Arduino.h>
#include "config.h"

// Heading target, turns on the spot and short slow moves (squaring up on walls).

extern float headingRef;   // absolute heading target (deg, multiple of 90, right = +)

void turnBy(float delta);                                // turn so the heading lands on headingRef
void alignToFrontWall(float target = FRONT_TARGET_CM);   // creep until the front reads target
long encAvg();                                           // average of both encoder counts
void driveStraightCm(float cm);                          // slow, gyro-held; cm < 0 = backwards
bool backIntoWall(float &cm);                            // back until both wheels stall

#endif // TURNS_H
