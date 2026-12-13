#ifndef TUNING_H
#define TUNING_H

#include <Arduino.h>

// Test and tuning runs (guide: Doc/straight_tuning.md). Each waits for the hand signal.
//
// Straight-line stages (set driveOpt to match the stage before calling, see the sketch):
//   1 = distance only, 2 = encoders only, 3 = gyro only, 4 = gyro + side walls
// fast = false: SPEED_EXPLORE, one move per cell. fast = true: TUNE_FAST_ROW (SPEED_FAST3), all cells in one move.

void printStageHeader(uint8_t stage, uint8_t cells, bool fast);   // selects the speed row too
void stageRun(uint8_t stage, uint8_t cells, bool fast);          // one run + RESULT line

// Wall-centring autotune in a straight corridor (sets startSet.. of 12 gain sets).
void runWallAutotune(int startSet, int movesEachWay);

// Robot in a dead-end cell facing OUT of it:
void deadEndTest();   // back into the wall, measure BUMP_TO_CENTER_CM (touches)
void centreTest();    // no-touch centring on the end wall and a side wall

#endif // TUNING_H
