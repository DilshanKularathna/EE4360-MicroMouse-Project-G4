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
//   3. missionMainMaze()   map the 9x9 from the end special cell (its start cell) until the
//                          white goal cell; save the map in EEPROM slot MAZE_SLOT_MAIN.
//   Speed run: goalRun() / otgGoalRun() on the saved 9x9 map, chosen with the DIP switch.
//
// Each stage sets the driveOpt / mazeOpt fields it needs; the rest (dead-end centring etc.)
// stays as the sketch set it. Call lineBegin() once in setup() first.

// Stage 1. Waits for the hand signal (inside exploreMaze). true = special cell found, map saved.
// patternStop = false: the special cell is found from the map only (the maze exit, method A).
bool missionSmallMaze(uint8_t size = 4, bool patternStop = true);

// Stage 2. finishMarker = true right after stage 1 (the move may have stopped in the middle of
// the pattern); false when the robot was placed by hand on the second white strip.
// On success (stopped on the end special cell) it also centres the robot on that cell.
// sideTurns: passed to missionCentreEndCell().
LineModeResult missionLine(bool finishMarker, bool sideTurns = true);

// Quick stage 2 (mission_run DIP setting 9 only; missionLine above is not affected): the robot
// stands on the start special cell facing the line. fastCm > 0: the first fastCm of the line search
// at QUICK_LINE_APPROACH_DUTY. Quick line mode (QUICK_* speeds, brake zone from the saved line
// length, gyro running over the end cell) and missionCentreEndCellQuick(). Prints the per-phase
// times on Serial and in the run log.
LineModeResult missionLineQuick(float fastCm);

// Quick variant of missionCentreEndCell() (separate code, the std one is untouched): the gyro runs
// over the end cell so there is no recalibration, small skew as a heading offset instead of a turn,
// forward correction only from QUICK_FWD_MIN_CM, no 90-degree side centring unless QUICK_SIDE_TURNS.
// All QUICK_* values are in config.h.
void missionCentreEndCellQuick();

// Centre on the end special cell (= 9x9 start cell; walls left and right, open ahead and behind).
// 1. Square up: turn by the skew measured from the band edges (outer IR sensors).
// 2. Forward: from the marker bands (black-square middle = cell centre, IR array
//    IR_ARRAY_AHEAD_CM in front of the axle).
// 3. Sideways: if off centre, turn left, centre on the left wall with the front sensor, turn back.
//    sideTurns = false: step 3 is skipped (no 90 turns); steps 1 and 2 still run.
// Ends square to the cell, facing 9x9 North, gyro yaw reset to 0.
void missionCentreEndCell(bool sideTurns = true);

// Stages 1 + 2 in a row (one hand signal). true = the line was followed to its end.
bool missionSmallAndLine(uint8_t size = 4, bool patternStop = true);

// Stage 3. fromLine = true right after missionLine() (already centred on the end special cell,
// no hand signal); false = placed there by hand facing the 9x9, waits for the hand signal.
// true = white cell found, robot stopped on it, map saved.
bool missionMainMaze(bool fromLine, bool exploreAll = false);   // exploreAll: map every reachable cell

// Competition firmware entry, DIP switch read once at reset (SW1 = bit 0):
//   all off       full run: 4x4 -> line -> 9x9 mapping (start bottom-left of the 4x4)
//   SW1           line + 9x9 mapping (start on the special cell facing the line)
//   SW3           9x9 mapping only (start on the end special cell facing the 9x9)
//   SW2           speed runs on the saved 9x9 map (start on the end special cell facing the 9x9)
//   SW2 + SW3     the same with on-the-go turns
//   SW4           IR calibration: slide the robot by hand for 8 s, saved in EEPROM (LED shows result)
//   SW4 + SW1     forget the IR calibration (back to the config.h values)
//   all on        erase both saved maps
// After a 9x9 mapping, or in the speed-run settings, every hand signal starts one speed run.
void missionMain();

// Line start -> 9x9 only (no 4x4): DIP SW1-SW3 (SW4 ignored). All off = mapping run (line, end cell,
// whole 9x9 mapped, map saved); SW1 = fast run (line, end cell, shortest route at fast speed).
// Details in Mission.cpp.
void missionLineMain();

// Complete competition firmware (env:mission_run). DIP read once at reset; the serial monitor
// prints the switches, the setting number and its name. One run per reset (no hand signal: the
// run starts 3 s after the reset).
// On-the-go settings: the 4x4 part is on-the-go too (MISSION_OTG_4X4, MISSION_OTG_4X4_PROFILE).
// No centring in the 4x4 start cell (MISSION_START_CENTRE): place the axle on the cell centre.
//   SW1           MAPPING RUN: 4x4 (any cell, any facing) -> special cell = the 4x4 exit -> line ->
//                 end special cell -> 9x9 mapped -> maps saved.
//   SW2           FAST RUN: robot in the 4x4 cell the mapping run started from, SAME facing ->
//                 known route to the 4x4 exit -> line -> end cell -> shortest route to the white
//                 cell, stop-and-turn at STOP_RUN_SPEED (saved maps).
//   SW1+SW3       the SW2 fast run, 9x9 with on-the-go turns, profile 70 (OtgTurnConfig70.h)
//   SW2+SW3       the SW2 fast run, 9x9 with on-the-go turns, profile 80 (OtgTurnConfig80.h)
//   SW4           as SW1+SW3 (70), but no 90-turn sideways centring on the end special cell
//   SW1+SW4       QUICK fast run: on-the-go 70 + quick special cells (config.h QUICK_*)
//   SW2+SW4       FLOW fast run: on-the-go 70, no stop at the 4x4 exit (when straight ahead) and on
//                 the end special cell, front-wall safety stop (MissionFlow.h, lib/SafetyStop)
//   SW3           FLOW fast run as SW2+SW4, but on-the-go profile 60 (OtgTurnConfig60.h)
//   SW3+SW4       as SW3, and the line at duty 60 (FLOW_LINE_BASE_DUTY_SLOW)
//   SW1+SW2+SW3   FLOW fast run for tuning the line: on-the-go FLOW_TUNE_PROFILE, line duties, slow
//                 error and PID gains from config.h FLOW_TUNE_* (set them with -D flags in env:mission_run)
//   all on        erase the WHOLE EEPROM: both maps, run logs, IR calibration, saved line data
//   anything else (all off included): nothing, the robot stays still.
void missionRunMain();

#endif // MISSION_H
