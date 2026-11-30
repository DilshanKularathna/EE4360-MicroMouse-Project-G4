#include "MazeSolve.h"
#include <string.h>

bool canMove(const Maze &maze, uint8_t cell, uint8_t dir, bool knownOnly) {
    if (maze.neighbour(cell, dir) == MAZE_NO_CELL) return false;
    if (maze.hasWall(cell, dir)) return false;
    return !knownOnly || maze.isKnown(cell, dir);
}

// Breadth-first flood. queue[0..tail-1] already holds the targets (dist 0).
// Every cell enters the queue at most once.
static void flood(const Maze &maze, uint8_t queue[], uint8_t tail, bool knownOnly, uint8_t dist[]) {
    uint8_t head = 0;
    while (head < tail) {
        uint8_t cell = queue[head++];
        for (uint8_t dir = 0; dir < 4; dir++) {
            if (!canMove(maze, cell, dir, knownOnly)) continue;
            uint8_t next = maze.neighbour(cell, dir);
            if (dist[next] != MAZE_UNREACHABLE) continue;
            dist[next]    = dist[cell] + 1;
            queue[tail++] = next;
        }
    }
}

void floodToCell(const Maze &maze, uint8_t target, bool knownOnly, uint8_t dist[]) {
    uint8_t queue[MAZE_MAX_CELLS];
    memset(dist, MAZE_UNREACHABLE, MAZE_MAX_CELLS);
    if (target >= maze.cellCount()) return;
    dist[target] = 0;
    queue[0]     = target;
    flood(maze, queue, 1, knownOnly, dist);
}

void floodToUnvisited(const Maze &maze, uint8_t dist[]) {
    uint8_t queue[MAZE_MAX_CELLS];
    uint8_t tail = 0;
    memset(dist, MAZE_UNREACHABLE, MAZE_MAX_CELLS);
    for (uint8_t cell = 0; cell < maze.cellCount(); cell++) {
        if (maze.isVisited(cell)) continue;
        dist[cell]    = 0;
        queue[tail++] = cell;
    }
    flood(maze, queue, tail, false, dist);
}

bool nextExploreDir(const Maze &maze, uint8_t cell, uint8_t heading, uint8_t &dir) {
    uint8_t dist[MAZE_MAX_CELLS];
    floodToUnvisited(maze, dist);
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

bool shortestRouteProven(const Maze &maze, uint8_t start) {
    if (maze.goal() == MAZE_NO_CELL) return false;
    uint8_t known[MAZE_MAX_CELLS];
    uint8_t hopeful[MAZE_MAX_CELLS];
    floodToCell(maze, maze.goal(), true, known);
    floodToCell(maze, maze.goal(), false, hopeful);
    return known[start] != MAZE_UNREACHABLE && known[start] == hopeful[start];
}

static int8_t turnBetween(uint8_t from, uint8_t to) {
    uint8_t diff = (to - from) & 3;
    return (diff == 3) ? -1 : (int8_t)diff;
}

// Best direction to leave `cell` when facing `heading`: it must get one step closer to
// the goal, with the fewest 90 degree turns from here to the end. Returns that count.
static uint8_t bestStep(const Maze &maze, const uint8_t dist[], const uint8_t turns[][4],
                        uint8_t cell, uint8_t heading, uint8_t &dir) {
    const uint8_t order[4] = {heading, dirRight(heading), dirLeft(heading), dirBack(heading)};
    uint8_t best = MAZE_UNREACHABLE;
    for (uint8_t i = 0; i < 4; i++) {
        uint8_t d = order[i];
        if (!canMove(maze, cell, d, true)) continue;
        uint8_t next = maze.neighbour(cell, d);
        if (dist[next] != dist[cell] - 1) continue;
        int8_t  turn = turnBetween(heading, d);
        uint8_t cost = (turn < 0 ? -turn : turn) + turns[next][d];
        if (cost < best) {
            best = cost;
            dir  = d;
        }
    }
    return best;
}

int planRoute(const Maze &maze, uint8_t start, uint8_t heading, uint8_t goal,
              Move moves[], uint8_t maxMoves) {
    uint8_t dist[MAZE_MAX_CELLS];
    floodToCell(maze, goal, true, dist);
    if (dist[start] == MAZE_UNREACHABLE) return -1;

    // turns[cell][heading] = fewest turns from that state to the goal on a shortest route.
    // Filled outwards from the goal, one distance ring at a time.
    uint8_t turns[MAZE_MAX_CELLS][4];
    memset(turns, MAZE_UNREACHABLE, sizeof(turns));
    memset(turns[goal], 0, 4);

    uint8_t dir = heading;
    for (uint8_t ring = 1; ring <= dist[start]; ring++)
        for (uint8_t cell = 0; cell < maze.cellCount(); cell++)
            if (dist[cell] == ring)
                for (uint8_t h = 0; h < 4; h++)
                    turns[cell][h] = bestStep(maze, dist, turns, cell, h, dir);

    int     count = 0;
    uint8_t cell  = start;
    while (cell != goal) {
        bestStep(maze, dist, turns, cell, heading, dir);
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
