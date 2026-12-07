#ifndef MISSION_H
#define MISSION_H

#include <Arduino.h>
#include "LineFollower.h"

// The full competition run, as separate stages that can be called one by one or in a row:
//
//   1. missionSmallMaze()  explore the small 4x4 maze until the special cell (white strip /
//                          black square / white strip) is seen; save that map in EEPROM slot
//                          MAZE_SLOT_SMALL. The robot stops on the marker, facing the line.
//   2. missionLine()       find the line after the marker, follow it to its end (back on the
//                          black floor), stop.
//   3. (next)              explore the 9x9 maze from the end of the line.
//
// Each stage sets the driveOpt / mazeOpt fields it needs; the rest (dead-end centring etc.)
// stays as the sketch set it. Call lineBegin() once in setup() first.

// Stage 1. Waits for the hand signal (inside exploreMaze). true = special cell found, map saved.
bool missionSmallMaze(uint8_t size = 4);

// Stage 2. finishMarker = true right after stage 1 (the move may have stopped in the middle of
// the pattern); false when the robot was placed by hand on the second white strip.
// On success (stopped on the end special cell) it also centres the robot on that cell.
LineModeResult missionLine(bool finishMarker);

// Centre on the end special cell (= 9x9 start cell; walls left and right, open ahead and behind).
// 1. Square up: turn by the skew measured from the band edges (outer IR sensors).
// 2. Forward: from the marker bands (black-square middle = cell centre, IR array
//    IR_ARRAY_AHEAD_CM in front of the axle).
// 3. Sideways: turn left, centre on the left wall with the front sensor, turn back.
// Ends square to the cell, facing 9x9 North, gyro yaw reset to 0.
void missionCentreEndCell();

// Stages 1 + 2 in a row (one hand signal). true = the line was followed to its end.
bool missionSmallAndLine(uint8_t size = 4);

#endif // MISSION_H
