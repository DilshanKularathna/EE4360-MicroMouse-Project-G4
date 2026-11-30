#ifndef MAZE_SOLVE_H
#define MAZE_SOLVE_H

#include "Maze.h"

// Flood fill, exploration choice and shortest route.
//
// knownOnly = false: sides that were never sensed count as open (exploring).
// knownOnly = true : only sides sensed as open may be used (speed run).

const uint8_t MAZE_UNREACHABLE = 255;

bool canMove(const Maze &maze, uint8_t cell, uint8_t dir, bool knownOnly);

// dist[cell] = number of moves to the target(s). dist needs MAZE_MAX_CELLS entries.
void floodToCell(const Maze &maze, uint8_t target, bool knownOnly, uint8_t dist[]);
void floodToUnvisited(const Maze &maze, uint8_t dist[]);

// Next direction towards the nearest unvisited cell. Call after the current cell has
// been sensed and marked visited. false = no unvisited cell can be reached.
// Ties are broken in the order: straight, right, left, back.
bool nextExploreDir(const Maze &maze, uint8_t cell, uint8_t heading, uint8_t &dir);

// true = no unexplored shortcut from start to the goal can exist.
bool shortestRouteProven(const Maze &maze, uint8_t start);

struct Move {
    int8_t  turn;    // first turn: -1 left, 0 none, +1 right, 2 around
    uint8_t cells;   // then drive this many cells
};

// Shortest route over known cells; among equally short routes, the one with the fewest
// 90 degree turns. Returns the number of moves, 0 if already at the goal, -1 if there
// is no known route (or moves[] is too small).
int planRoute(const Maze &maze, uint8_t start, uint8_t heading, uint8_t goal,
              Move moves[], uint8_t maxMoves);

#endif // MAZE_SOLVE_H
