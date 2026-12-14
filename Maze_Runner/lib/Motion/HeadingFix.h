#ifndef HEADING_FIX_H
#define HEADING_FIX_H

#include <Arduino.h>

// Heading corrections from the side walls, applied after each straight move.
// During the move, samples of side distance / wall error vs distance driven are collected;
// after the move headingRef is corrected so that the gyro's "straight" matches the walls.
// Two methods (values in config.h):
//   hold fix (HOLD_*):      average gyro angle held between the walls minus the real angle to
//                           the corridor (from the slope of the wall error). driveOpt.holdFix
//   wall fit (WALL_FIT_*):  angle of each wall line vs the gyro. driveOpt.headingFromWalls
// The hold fix is tried first; the wall fit only runs when the hold fix made no correction.

extern float headingFixTotal;   // sum of all corrections in this run (deg)

void headingFixClear();                                          // start of a move
void headingFixWallSample(int sensorTurn, float d, float l, float r);   // after each side reading
void headingFixHoldSample(int sensorTurn, float l, float r);            // after each side reading
void headingFixAfterMove(bool moveOk);                           // end of a move

#endif // HEADING_FIX_H
