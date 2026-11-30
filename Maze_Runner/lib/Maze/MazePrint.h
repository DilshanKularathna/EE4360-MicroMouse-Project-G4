#ifndef MAZE_PRINT_H
#define MAZE_PRINT_H

#include <Arduino.h>
#include "Maze.h"
#include "MazeSolve.h"

// Draws the map. Walls: --- and |   Not sensed yet: . and :
// Cells: G = goal, x = not visited. North is at the top, cell (0,0) bottom-left.
void printMaze(const Maze &maze, Print &out);

// Prints a route such as "F2 R F1 L F3" (F = cells, R/L/B = turns).
void printRoute(const Move moves[], int count, Print &out);

#endif // MAZE_PRINT_H
