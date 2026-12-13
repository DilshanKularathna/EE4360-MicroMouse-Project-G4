#ifndef MAZE_NAV_H
#define MAZE_NAV_H

#include <Arduino.h>
#include "config.h"
#include "Maze.h"
#include "MazeSolve.h"

// The robot inside the maze: map, position, heading, facing a direction, centring on walls,
// driving one cell or a planned route.

// Options for mapping and goal runs. Set by the sketch (from its build flags).
struct MazeRunOptions {
    uint8_t             size          = 4;                // cells per side (max 9)
    uint8_t             fixedGoal     = MAZE_NO_CELL;     // goal when driveOpt.whiteCheck is off
    bool                proveShortest = true;             // explore until the fastest route is proven
    RouteCost           routeCost     = {ROUTE_CELL_TIME, ROUTE_TURN90_TIME, ROUTE_TURN180_TIME};
    bool                deadEndCentre = false;            // no-touch centring at dead ends and the start
    bool                deadEndSquare = false;            // back into the wall at dead ends (touches)
    bool                deadEnd180    = false;            // with deadEndCentre: centre on the end wall,
                                                          // then ONE 180 turn (no side-wall centring)
    const SpeedProfile *goalSpeed     = &SPEED_FAST3;     // speed row for the goal run
    bool                stopAtMarker  = false;            // special cell (white-black-white marker)
                                                          // seen -> mapping ends there: the marker
                                                          // cell becomes the goal, the map is saved
                                                          // (needs driveOpt.lineMarker + lineBegin())
    uint8_t             storeSlot     = 0;                // EEPROM map slot (MazeStore.h MazeSlot)
    bool                fromLine      = false;            // 9x9 right after the line (lib/Mission): the
                                                          // robot is already centred on the start cell,
                                                          // yaw 0 = North -> no hand signal, no start
                                                          // centring
    bool                startMiddle   = false;            // start in the middle cell of the grid, not
                                                          // the bottom-left: the maze may lie in any
                                                          // direction. The grid needs maze + 1 cells
                                                          // of room on every side of the start (the
                                                          // exit cell outside the maze must fit too)
    uint8_t             realSize      = 0;                // startMiddle: cells per side of the REAL
                                                          // maze (4 for the 4x4); 0 = (size + 1) / 2
    bool                exploreAll    = false;            // map every reachable cell, not only until
                                                          // the goal (or the proof) - then the route
                                                          // to the goal is the true shortest
    bool                proveByRoute  = false;            // proveShortest with routeCandidateCells
                                                          // (low stack) instead of usefulUnvisited
    bool                fastBacktrack = false;           // mapping: drive through already visited
                                                          // cells as one route (no stop and sensing
                                                          // in each), straights in one move
    bool                driveToGoal   = true;            // after mapping: drive back to the goal if
                                                          // the robot is elsewhere (false: stop there)
    bool                startNotGoal  = false;            // the start cell is the end special cell: its
                                                          // white strip must not count as the white goal
};
extern MazeRunOptions mazeOpt;

// ---- State ----
extern Maze    mazeMap;
extern uint8_t mazeCell;                      // where the robot is
extern uint8_t mazeStart;                     // start cell (0 = bottom-left; set by exploreMaze)
extern uint8_t mazeHeading;                   // where it faces (North = the way it was placed)
extern Move    mazeRoute[MAZE_MAX_CELLS];
extern bool    mazeAbort;                     // a move went wrong: the run stops
extern float   arrivalWhiteCm;                // white seen driving into this cell (-1 = no move)

// ---- Turning and centring ----
void faceDir(uint8_t dir);                    // turn to an absolute direction
void faceDirSquaring(uint8_t dir);            // same, but centre/square at a dead end first
bool atDeadEnd();
void centreOnFrontWall(const __FlashStringHelper *name);
void deadEndCentre(uint8_t exitDir);          // no-touch dead-end centring, ends facing exitDir
void startCentre();                           // centre on the start cell's back and left walls
bool squareOnBackWall();                      // back into the wall, reset the gyro (touches)
void startOfRun();                            // start cell, facing North, gyro zeroed, centred

// ---- Driving ----
bool driveOneCell(bool updateMap);            // one cell; front checked first
bool driveStraightCells(uint8_t cells);       // several cells in one move (map not changed)
bool driveRoute(const Move moves[], int count);

#endif // MAZE_NAV_H
