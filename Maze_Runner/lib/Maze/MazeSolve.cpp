#include "MazeSolve.h"
#include <string.h>

bool canMove(const Maze &maze, uint8_t cell, uint8_t dir, bool knownOnly) {
    if (maze.neighbour(cell, dir) == MAZE_NO_CELL) return false;
    if (maze.hasWall(cell, dir)) return false;
    return !knownOnly || maze.isKnown(cell, dir);
}

// ================================================================
// EXPLORING: breadth-first flood from the target cells
// ================================================================

void floodToUnvisited(const Maze &maze, uint8_t dist[], const uint8_t *targets) {
    uint8_t queue[MAZE_MAX_CELLS];
    uint8_t head = 0, tail = 0;
    memset(dist, MAZE_UNREACHABLE, MAZE_MAX_CELLS);
    for (uint8_t cell = 0; cell < maze.cellCount(); cell++) {
        if (maze.isVisited(cell) || (targets && !maskHas(targets, cell))) continue;
        dist[cell]    = 0;
        queue[tail++] = cell;
    }
    while (head < tail) {                 // every cell enters the queue at most once
        uint8_t cell = queue[head++];
        for (uint8_t dir = 0; dir < 4; dir++) {
            if (!canMove(maze, cell, dir, false)) continue;
            uint8_t next = maze.neighbour(cell, dir);
            if (dist[next] != MAZE_UNREACHABLE) continue;
            dist[next]    = dist[cell] + 1;
            queue[tail++] = next;
        }
    }
}

bool nextExploreDir(const Maze &maze, uint8_t cell, uint8_t heading, uint8_t &dir,
                    const uint8_t *targets) {
    uint8_t dist[MAZE_MAX_CELLS];
    floodToUnvisited(maze, dist, targets);
    if (dist[cell] == MAZE_UNREACHABLE) return false;

    const uint8_t order[4] = {heading, dirRight(heading), dirLeft(heading), dirBack(heading)};
    uint8_t best = MAZE_UNREACHABLE;
    for (uint8_t i = 0; i < 4; i++) {
        if (!canMove(maze, cell, order[i], false)) continue;
        uint8_t d = dist[maze.neighbour(cell, order[i])];
        if (d < best) {
            best = d;
            dir  = order[i];
        }
    }
    return best != MAZE_UNREACHABLE;
}

// ================================================================
// ROUTE TIME: Dijkstra over states (cell, heading)
// A state is "standing in the cell, facing heading". Leaving in direction dir costs
// stepTime(heading, dir) and gives the state (neighbour in dir, dir).
// ================================================================

typedef uint16_t RouteTimes[MAZE_MAX_CELLS][4];

static uint16_t stepTime(const RouteCost &cost, uint8_t heading, uint8_t dir) {
    uint8_t turn = (dir - heading) & 3;
    if (turn == 0) return cost.cell;
    return cost.cell + (turn == 2 ? cost.turn180 : cost.turn90);
}

// toCell = true : t[c][h] = fastest time from (c, h) to `cell` (any final heading).
// toCell = false: t[c][h] = fastest time from (`cell`, `heading`) to (c, h).
// ROUTE_NO_TIME = no route.
static void routeTimes(const Maze &maze, uint8_t cell, uint8_t heading, bool toCell,
                       bool knownOnly, const RouteCost &cost, RouteTimes t) {
    uint16_t open[MAZE_MAX_CELLS * 4];    // reached but not final yet, as cell * 4 + heading
    uint16_t nOpen = 0;

    // A state enters `open` the first time it is reached, so open[] cannot overflow
    auto reach = [&](uint8_t c, uint8_t h, uint32_t time) {
        if (time >= t[c][h]) return;      // also drops sums past ROUTE_NO_TIME
        if (t[c][h] == ROUTE_NO_TIME) open[nOpen++] = c * 4 + h;
        t[c][h] = (uint16_t)time;
    };

    memset(t, 0xFF, sizeof(RouteTimes));  // ROUTE_NO_TIME everywhere
    for (uint8_t h = 0; h < 4; h++)
        if (toCell || h == heading) reach(cell, h, 0);

    while (nOpen > 0) {
        // Take the open state with the lowest time: its time is now final
        uint16_t pick = 0;
        for (uint16_t i = 1; i < nOpen; i++)
            if (t[open[i] / 4][open[i] % 4] < t[open[pick] / 4][open[pick] % 4]) pick = i;
        uint8_t c = open[pick] / 4;
        uint8_t h = open[pick] % 4;
        open[pick] = open[--nOpen];
        uint32_t now = t[c][h];

        if (toCell) {
            // Who gets here: a robot in `prev` facing any way, leaving in direction h
            uint8_t prev = maze.neighbour(c, dirBack(h));
            if (prev == MAZE_NO_CELL || !canMove(maze, prev, h, knownOnly)) continue;
            for (uint8_t ph = 0; ph < 4; ph++) reach(prev, ph, now + stepTime(cost, ph, h));
        } else {
            for (uint8_t dir = 0; dir < 4; dir++)
                if (canMove(maze, c, dir, knownOnly))
                    reach(maze.neighbour(c, dir), dir, now + stepTime(cost, h, dir));
        }
    }
}

uint16_t routeTime(const Maze &maze, uint8_t start, uint8_t heading, uint8_t goal,
                   bool knownOnly, const RouteCost &cost) {
    if (start >= maze.cellCount() || goal >= maze.cellCount()) return ROUTE_NO_TIME;
    RouteTimes t;
    routeTimes(maze, goal, 0, true, knownOnly, cost, t);
    return t[start][heading & 3];
}

bool fastestRouteProven(const Maze &maze, uint8_t start, uint8_t heading, const RouteCost &cost) {
    if (maze.goal() == MAZE_NO_CELL) return false;
    uint16_t known = routeTime(maze, start, heading, maze.goal(), true, cost);
    return known != ROUTE_NO_TIME && known == routeTime(maze, start, heading, maze.goal(), false, cost);
}

// A route through an unvisited cell can only beat the known route if
// (hopeful time start -> cell) + (hopeful time cell -> goal) is lower, for the same heading
// in the cell. Every side of a visited cell is sensed, so a faster hopeful route always runs
// through at least one unvisited cell: 0 marked cells = the known route is the fastest.
uint8_t usefulUnvisited(const Maze &maze, uint8_t start, uint8_t heading, const RouteCost &cost,
                        uint8_t targets[]) {
    memset(targets, 0, MAZE_MASK_BYTES);
    if (maze.goal() == MAZE_NO_CELL || start >= maze.cellCount()) return 0;

    uint16_t   known = routeTime(maze, start, heading, maze.goal(), true, cost);
    RouteTimes fromStart, toGoal;
    routeTimes(maze, start, heading, false, false, cost, fromStart);
    routeTimes(maze, maze.goal(), 0, true, false, cost, toGoal);

    uint8_t count = 0;
    for (uint8_t cell = 0; cell < maze.cellCount(); cell++) {
        if (maze.isVisited(cell)) continue;
        for (uint8_t h = 0; h < 4; h++) {
            if ((uint32_t)fromStart[cell][h] + toGoal[cell][h] < known) {
                maskSet(targets, cell);
                count++;
                break;
            }
        }
    }
    return count;
}

// Low-memory proof (one RouteTimes on the stack, as planRoute): the fastest route with every
// unknown wall taken as open is compared with the fastest known route. If it is faster, its
// unvisited cells are marked in `targets` (exploring them either confirms it or finds the wall
// that blocks it). Repeated after every cell, this ends when the known route is proven fastest.
uint8_t routeCandidateCells(const Maze &maze, uint8_t start, uint8_t heading, const RouteCost &cost,
                            uint8_t targets[]) {
    memset(targets, 0, MAZE_MASK_BYTES);
    uint8_t goal = maze.goal();
    if (goal == MAZE_NO_CELL || start >= maze.cellCount()) return 0;
    RouteTimes t;
    routeTimes(maze, goal, 0, true, true, cost, t);
    uint16_t known = t[start][heading & 3];
    routeTimes(maze, goal, 0, true, false, cost, t);
    if (t[start][heading & 3] >= known) return 0;       // nothing unknown can be faster: proven

    // Follow the hopeful route (same tie order as planRoute) and mark its unvisited cells
    uint8_t  count = 0;
    uint8_t  cell  = start;
    uint16_t steps = 0;
    heading &= 3;
    while (cell != goal && ++steps <= 4 * maze.cellCount()) {
        const uint8_t order[4] = {heading, dirRight(heading), dirLeft(heading), dirBack(heading)};
        uint32_t best = ROUTE_NO_TIME;
        uint8_t  dir  = heading;
        for (uint8_t i = 0; i < 4; i++) {
            if (!canMove(maze, cell, order[i], false)) continue;
            uint32_t time = (uint32_t)stepTime(cost, heading, order[i]) +
                            t[maze.neighbour(cell, order[i])][order[i]];
            if (time < best) {
                best = time;
                dir  = order[i];
            }
        }
        if (best == ROUTE_NO_TIME) break;
        cell    = maze.neighbour(cell, dir);
        heading = dir;
        if (!maze.isVisited(cell) && !maskHas(targets, cell)) {
            maskSet(targets, cell);
            count++;
        }
    }
    return count;
}

// ================================================================
// FASTEST ROUTE
// ================================================================

static int8_t turnBetween(uint8_t from, uint8_t to) {
    uint8_t diff = (to - from) & 3;
    return (diff == 3) ? -1 : (int8_t)diff;
}

int planRoute(const Maze &maze, uint8_t start, uint8_t heading, uint8_t goal,
              const RouteCost &cost, Move moves[], uint8_t maxMoves) {
    if (start >= maze.cellCount() || goal >= maze.cellCount()) return -1;
    RouteTimes t;
    routeTimes(maze, goal, 0, true, true, cost, t);
    if (t[start][heading] == ROUTE_NO_TIME) return -1;

    // Follow the times down to the goal. Ties go straight first, then right, left, back.
    // A fastest route never repeats a state, so 4 * cells steps is a safe limit.
    int      count = 0;
    uint8_t  cell  = start;
    uint16_t steps = 0;
    while (cell != goal) {
        if (++steps > 4 * maze.cellCount()) return -1;
        const uint8_t order[4] = {heading, dirRight(heading), dirLeft(heading), dirBack(heading)};
        uint32_t best = ROUTE_NO_TIME;
        uint8_t  dir  = heading;
        for (uint8_t i = 0; i < 4; i++) {
            if (!canMove(maze, cell, order[i], true)) continue;
            uint32_t time = (uint32_t)stepTime(cost, heading, order[i]) +
                            t[maze.neighbour(cell, order[i])][order[i]];
            if (time < best) {
                best = time;
                dir  = order[i];
            }
        }
        if (best == ROUTE_NO_TIME) return -1;

        if (count == 0 || dir != heading) {
            if (count >= maxMoves) return -1;
            moves[count].turn  = turnBetween(heading, dir);
            moves[count].cells = 1;
            count++;
        } else {
            moves[count - 1].cells++;       // same direction: merge into one straight run
        }
        cell    = maze.neighbour(cell, dir);
        heading = dir;
    }
    return count;
}
