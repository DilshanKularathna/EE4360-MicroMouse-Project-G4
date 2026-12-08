#ifndef MAZE_SOLVE_H
#define MAZE_SOLVE_H

#include "Maze.h"

// Exploration choice (flood fill) and the fastest route (time model, below).
//
// knownOnly = false: sides that were never sensed count as open (exploring, "hopeful").
// knownOnly = true : only sides sensed as open may be used (goal run).

const uint8_t MAZE_UNREACHABLE = 255;

bool canMove(const Maze &maze, uint8_t cell, uint8_t dir, bool knownOnly);

// ---- Exploring ----

// dist[cell] = number of moves to the nearest target cell. dist needs MAZE_MAX_CELLS entries.
// Targets: the unvisited cells marked in `targets` (a cell mask), or every unvisited cell
// when targets is nullptr.
void floodToUnvisited(const Maze &maze, uint8_t dist[], const uint8_t *targets = nullptr);

// Next direction towards the nearest target cell (see floodToUnvisited). Call after the
// current cell has been sensed and marked visited. false = no target can be reached.
// Ties are broken in the order: straight, right, left, back.
bool nextExploreDir(const Maze &maze, uint8_t cell, uint8_t heading, uint8_t &dir,
                    const uint8_t *targets = nullptr);

// ---- Route time ----
// The goal run stops before every turn (gyro refresh, sensing, squaring, turn, restart), so
// a turn costs far more than a cell. Routes are compared by estimated time:
//     cells * cell  +  90 degree turns * turn90  +  U-turns * turn180
// Any time unit works as long as a whole route stays below ROUTE_NO_TIME.
struct RouteCost {
    uint16_t cell;      // one cell of a straight (must be > 0)
    uint16_t turn90;    // a 90 degree turn, including the stop and restart around it
    uint16_t turn180;   // a U-turn, the same
};
const uint16_t ROUTE_NO_TIME = 0xFFFF;   // no route

// Estimated time of the fastest route from `start`, facing `heading`, to `goal`.
uint16_t routeTime(const Maze &maze, uint8_t start, uint8_t heading, uint8_t goal,
                   bool knownOnly, const RouteCost &cost);

// true = no unexplored part of the maze can hold a faster route to the goal.
bool fastestRouteProven(const Maze &maze, uint8_t start, uint8_t heading, const RouteCost &cost);

// Marks in `targets` (a cell mask, MAZE_MASK_BYTES) the unvisited cells that a route faster
// than the best known one could still pass through, and returns how many.
// 0 = the known route is proven fastest (or there is no goal): nothing is left to explore.
uint8_t usefulUnvisited(const Maze &maze, uint8_t start, uint8_t heading, const RouteCost &cost,
                        uint8_t targets[]);

// Same purpose with far less stack (about half of usefulUnvisited): marks the unvisited cells
// of the fastest hopeful route (unknown walls open) when it beats the known route.
// 0 = the known route is proven fastest (or there is no goal).
uint8_t routeCandidateCells(const Maze &maze, uint8_t start, uint8_t heading, const RouteCost &cost,
                            uint8_t targets[]);

struct Move {
    int8_t  turn;    // first turn: -1 left, 0 none, +1 right, 2 around
    uint8_t cells;   // then drive this many cells
};

// Fastest route over known cells (RouteCost). Returns the number of moves, 0 if already at
// the goal, -1 if there is no known route (or moves[] is too small).
int planRoute(const Maze &maze, uint8_t start, uint8_t heading, uint8_t goal,
              const RouteCost &cost, Move moves[], uint8_t maxMoves);

#endif // MAZE_SOLVE_H
