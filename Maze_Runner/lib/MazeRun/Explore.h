#ifndef EXPLORE_H
#define EXPLORE_H

#include <Arduino.h>

// Mapping run: explore the maze from the start cell, record walls, find the white cell
// (the goal), stop on it and save the map to EEPROM. Options in mazeOpt / driveOpt.

extern uint8_t whiteCell;    // white special cell (the goal), once found

void senseCell();            // stopped on a cell centre: record walls, check the floor, mark visited
void checkWhiteCell();       // floor of this cell white? -> goal
int  planGoalRoute();        // fastest known route start -> goal into mazeRoute, printed with its
                             // estimated time; returns the move count (-1 = no known route)
void printGoalRoute();       // the same, plus whether it is proven fastest
bool exploreMaze();          // whole mapping run; true = a map with a goal was saved

#endif // EXPLORE_H
