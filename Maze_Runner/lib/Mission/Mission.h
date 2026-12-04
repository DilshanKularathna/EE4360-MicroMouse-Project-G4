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
LineModeResult missionLine(bool finishMarker);

// Stages 1 + 2 in a row (one hand signal). true = the line was followed to its end.
bool missionSmallAndLine(uint8_t size = 4);

#endif // MISSION_H
