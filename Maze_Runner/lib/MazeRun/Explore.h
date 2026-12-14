#ifndef EXPLORE_H
#define EXPLORE_H

#include <Arduino.h>

// Mapping run: explore the maze from the start cell, record walls, find the white cell
// (the goal), stop on it and save the map to EEPROM. Options in mazeOpt / driveOpt.

extern uint8_t whiteCell;    // white special cell (the goal), once found
extern uint8_t markerCell;
extern uint8_t mazeExitDir;   // side of the exit cell the line leaves through (with mazeExitStart)
extern bool    mazeExitStart; // stage 1 ended on the maze exit cell (method A), at its centre,
                              // facing the exit: line mode searches for the line from there   // special cell with the line marker (mazeOpt.stopAtMarker), once seen

void senseCell();            // stopped on a cell centre: record walls, check the floor, mark visited
void checkWhiteCell();       // floor of this cell white? -> goal
int  planGoalRoute();        // fastest known route start -> goal into mazeRoute, printed with its
                             // estimated time; returns the move count (-1 = no known route)
void printGoalRoute();       // the same, plus whether it is proven fastest
bool exploreMaze();          // whole mapping run; true = a map with a goal was saved
                             // With mazeOpt.stopAtMarker: ends as soon as the special cell is
                             // seen and saves the map with that cell as the goal. The robot is
                             // then left where the move stopped (on the marker, facing the line)
                             // for runLineMode(true).

#endif // EXPLORE_H
